use crate::sweep_topology::{curve_to_plane_parameters, parameter_line};
use crate::topology::{
    BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord, ShellRecord, VertexRecord,
};
use crate::{make_line, make_plane, make_revolution, NurbsCurve, NurbsSurface, Vec3, Vec4};

#[path = "curved_ring.rs"]
mod curved_ring;
#[path = "level_sweep.rs"]
mod level_sweep;
#[path = "partial_resolution.rs"]
mod partial_resolution;

/// The revolve and offset paths can both expose a rounded support with
/// open corner trims. Share one switch with the downstream blend solver.
pub fn octant_exact_enabled() -> bool {
    crate::switch!("BREP_BLEND_OCTANT_EXACT", true)
}

/// Small circular lands require the exact sector setback, closed support
/// trims and an imprint that preserves their sections at Boolean assembly.
pub fn profile_scale_enabled() -> bool {
    crate::switch!("BREP_REVOLVE_PROFILE_SCALE", true)
        && crate::switch!("BREP_CHAMFER_SECTOR_ANGLE", true)
        && brep_boolean::imprint::loopback_scale_enabled()
        && octant_exact_enabled()
}


const TOLERANCE: f64 = 1e-5;

fn next_id(counter: &mut u64) -> u64 {
    let id = *counter;
    *counter += 1;
    id
}

fn rotate_point(point: Vec3, origin: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    let vector = point.sub(origin);
    let cosine = angle.cos();
    let sine = angle.sin();
    origin
        .add(vector.scale(cosine))
        .add(axis.cross(vector).scale(sine))
        .add(axis.scale(axis.dot(vector) * (1.0 - cosine)))
}

fn rotate_curve(
    curve: &NurbsCurve,
    origin: Vec3,
    axis: Vec3,
    angle: f64,
) -> Result<NurbsCurve, String> {
    NurbsCurve::new(
        curve.degree,
        curve.knots.clone(),
        curve
            .control_points
            .iter()
            .map(|point| {
                let euclidean = Vec3::new(point.x / point.w, point.y / point.w, point.z / point.w);
                Vec4::from_point(rotate_point(euclidean, origin, axis, angle), point.w)
            })
            .collect(),
    )
}

fn signed_profile_area(
    curves: &[NurbsCurve],
    origin: Vec3,
    radial: Vec3,
    axis: Vec3,
) -> Result<f64, String> {
    let mut area = 0.0;
    for curve in curves {
        let [start, end] = curve.domain()?;
        let mut previous = curve.evaluate(start)?;
        for index in 1..=64 {
            let point = curve.evaluate(start + (end - start) * index as f64 / 64.0)?;
            let a = previous.sub(origin);
            let b = point.sub(origin);
            area += 0.5 * (a.dot(radial) * b.dot(axis) - b.dot(radial) * a.dot(axis));
            previous = point;
        }
    }
    Ok(area)
}

struct RevolveProfile {
    curves: Vec<NurbsCurve>,
    points: Vec<Vec3>,
    axis_points: Vec<bool>,
    axis_band: f64,
    /// The axis points that lay ON the axis before the snap above (to 1e-12
    /// of the profile's size): only these may be built as a pinch. A point
    /// snapped from off the axis is a generatrix the revolve cannot hold that
    /// close, and stays refused (`suite_fillet_dependability::
    /// a_near_full_round_never_returns_a_body_off_its_closed_form`).
    exact_axis_points: Vec<bool>,
    axis_curves: Vec<bool>,
    /// For each entry of `curves`, true when it is a straight segment lying
    /// (within tolerance) in a plane PERPENDICULAR to the axis — a radial
    /// generatrix.  Revolving one sweeps a flat disk/annulus sector, so the
    /// partial-revolve side face is genuinely PLANAR and is built with a
    /// `make_plane` carrier (not `make_revolution`); otherwise the shallow
    /// "cone" carrier is misrecognized (conical, not planar) and its boolean
    /// intersections fall to the marcher and shed slivers.
    radial_curves: Vec<bool>,
    radial: Vec3,
    axis: Vec3,
    /// For each entry of `curves`, the index of the INPUT curve it came
    /// from.  Winding normalization reverses the loop and axis-lying
    /// curves produce no side face, so callers cannot recover this mapping
    /// from the emitted face order — side-face names must travel through
    /// it (the extrude naming permutation bug, revolve edition).
    input_indices: Vec<usize>,
}

/// A straight two-point segment: moving either end keeps it straight.
fn is_segment(curve: &NurbsCurve) -> bool {
    curve.degree == 1 && curve.control_points.len() == 2
}

/// True when the curve interpolates its first (`at_start`) or last control
/// point, so that control point IS the curve's end.
fn clamped_at(curve: &NurbsCurve, at_start: bool) -> bool {
    let order = curve.degree + 1;
    let knots = &curve.knots;
    if at_start {
        knots[..order].iter().all(|knot| *knot == knots[0])
    } else {
        knots[knots.len() - order..].iter().all(|knot| *knot == knots[knots.len() - 1])
    }
}

fn end_control_point(curve: &NurbsCurve, at_start: bool) -> Vec3 {
    let point = if at_start {
        curve.control_points[0]
    } else {
        curve.control_points[curve.control_points.len() - 1]
    };
    Vec3::new(point.x / point.w, point.y / point.w, point.z / point.w)
}

/// Move a clamped end to `target`, its weight kept.
fn move_end(curve: &mut NurbsCurve, at_start: bool, target: Vec3) -> Result<(), String> {
    let mut control_points = curve.control_points.clone();
    let index = if at_start { 0 } else { control_points.len() - 1 };
    control_points[index] = Vec4::from_point(target, control_points[index].w);
    *curve = NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)?;
    Ok(())
}

/// Make every junction of the closed chain exact. Where a straight segment
/// meets a curve that is not one, the segment's end moves (it stays straight
/// and the curve stays exact); otherwise the next curve's start moves onto
/// the previous curve's end, the sketch chainer's convention. Junctions whose
/// ends are not clamped are left as they are. Returns whether anything moved.
fn weld_junctions(curves: &mut [NurbsCurve]) -> Result<bool, String> {
    let count = curves.len();
    let mut moved = false;
    for index in 0..count {
        let next = (index + 1) % count;
        if !clamped_at(&curves[index], false) || !clamped_at(&curves[next], true) {
            continue;
        }
        let end = end_control_point(&curves[index], false);
        let start = end_control_point(&curves[next], true);
        if end.x == start.x && end.y == start.y && end.z == start.z {
            continue;
        }
        if is_segment(&curves[index]) && !is_segment(&curves[next]) {
            move_end(&mut curves[index], false, start)?;
        } else {
            move_end(&mut curves[next], true, end)?;
        }
        moved = true;
    }
    Ok(moved)
}

/// A partial revolve builds a radial generatrix's side face on a plane
/// perpendicular to the axis (`radial_plane_face`), while its edges are the
/// profile's own curves. `is_straight_radial` admits a slope, so without this
/// the plane sits between the segment's two axial coordinates and every edge
/// of the face stands off it by up to half their difference. Each run of
/// consecutive radial segments is given one axial coordinate: that of the
/// run's end vertices whose outer neighbour is not a straight segment (moving
/// such a vertex would bend the curve), their mean if there are two, and the
/// mean over the run's vertices when every neighbour is straight. Returns
/// whether anything moved.
fn flatten_radial_generatrices(
    curves: &mut [NurbsCurve],
    radial: &[bool],
    axis_point: Vec3,
    axis: Vec3,
) -> Result<bool, String> {
    let count = curves.len();
    let Some(first) = (0..count).find(|index| !radial[*index]) else {
        return Ok(false);
    };
    let axial = |point: Vec3| point.sub(axis_point).dot(axis);
    let mut moved = false;
    let mut offset = 1;
    while offset <= count {
        let begin = (first + offset) % count;
        if !radial[begin] {
            offset += 1;
            continue;
        }
        let mut run = vec![begin];
        while radial[(run[run.len() - 1] + 1) % count] {
            run.push((run[run.len() - 1] + 1) % count);
        }
        offset += run.len();
        // Vertex k of the run is the start of run[k]; the last is the end of the run.
        let last = run[run.len() - 1];
        if run.iter().any(|index| !clamped_at(&curves[*index], true) || !clamped_at(&curves[*index], false)) {
            continue;
        }
        let mut vertices: Vec<Vec3> = run.iter().map(|index| end_control_point(&curves[*index], true)).collect();
        vertices.push(end_control_point(&curves[last], false));
        let before = (begin + count - 1) % count;
        let after = (last + 1) % count;
        let mut fixed = Vec::new();
        if !is_segment(&curves[before]) {
            fixed.push(axial(vertices[0]));
        }
        if !is_segment(&curves[after]) {
            fixed.push(axial(vertices[vertices.len() - 1]));
        }
        let pool: Vec<f64> = if fixed.is_empty() { vertices.iter().map(|point| axial(*point)).collect() } else { fixed };
        let target = pool.iter().sum::<f64>() / pool.len() as f64;
        for (k, vertex) in vertices.iter().enumerate() {
            let shift = target - axial(*vertex);
            if shift == 0.0 {
                continue;
            }
            let point = vertex.add(axis.scale(shift));
            let (incoming, outgoing) = if k == 0 {
                (before, run[0])
            } else if k == run.len() {
                (last, after)
            } else {
                (run[k - 1], run[k])
            };
            if clamped_at(&curves[incoming], false) {
                move_end(&mut curves[incoming], false, point)?;
            }
            if clamped_at(&curves[outgoing], true) {
                move_end(&mut curves[outgoing], true, point)?;
            }
            moved = true;
        }
    }
    Ok(moved)
}

const LEGACY_AXIS_BAND: f64 = TOLERANCE * 100.0;

/// Rule C. A full-turn ring at or above the bounded profile's resolution
/// must survive or get a named refusal. Preserve any tighter existing limit.
/// Sample the finite generatrices, excluding control hulls and the axis origin.
fn axis_band(curves: &[NurbsCurve], scaled: bool) -> Result<f64, String> {
    if !scaled {
        return Ok(LEGACY_AXIS_BAND);
    }
    let resolution = profile_resolution(curves)?;
    let tight = (resolution.diagonal * 1e-9).max(brep_geometry::tolerance::DEFAULT_MODEL);
    Ok(tight.min(LEGACY_AXIS_BAND).min(resolution.r.next_down()))
}

fn profile_resolution(curves: &[NurbsCurve]) -> Result<crate::Resolution, String> {
    let mut samples = Vec::new();
    for curve in curves {
        let [lo, hi] = curve.domain()?;
        // A segment reaches every coordinate extremum at an endpoint.
        let spans = if is_segment(curve) { 1 } else { 16 };
        for i in 0..=spans {
            let t = if i == spans { hi } else { lo + (hi - lo) * i as f64 / spans as f64 };
            samples.push(curve.evaluate(t)?);
        }
    }
    crate::Resolution::of_points(samples)
        .filter(|resolution| resolution.r.is_finite() && resolution.r > 0.)
        .ok_or_else(|| "revolveSolid: profile touches the axis".into())
}

fn prepare_profile(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    partial_turn: bool,
    source_r: Option<f64>,
    drawn: bool,
) -> Result<RevolveProfile, String> {
    // Full turns have their own compatibility guard for fitted cutters.
    let scaled = !partial_turn && profile_scale_enabled();
    let prepared = prepare_with_band(input, axis_point, axis_direction, partial_turn, scaled, source_r, drawn);
    // A fitted cutter's intended pole can land just across its fitted
    // axis. If the smaller band rejects the profile, retain a successful
    // legacy preparation, including all its crossing and pinch checks.
    if scaled && prepared.is_err() {
        if let Ok(previous) = prepare_with_band(input, axis_point, axis_direction, partial_turn, false, source_r, drawn) {
            if crate::debug_flag!("BREP_REVOLVE_SCALE_TRACE") {
                eprintln!("revolve profile retained original preparation");
            }
            return Ok(previous);
        }
    }
    prepared
}

fn prepare_with_band(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    flatten_radial: bool,
    scaled: bool,
    source_r: Option<f64>,
    drawn: bool,
) -> Result<RevolveProfile, String> {
    // one closed curve (an ellipse, a periodic spline) is a loop: cut in two, it is a profile
    if let [closed] = input {
        if let Some(halves) = crate::closed_curves::closed_curve_halves(closed)? {
            return prepare_with_band(&halves, axis_point, axis_direction, flatten_radial, scaled, source_r, drawn);
        }
    }
    if input.len() < 2 {
        return Err("profile needs at least 2 curves".into());
    }
    let axis = axis_direction.normalized()?;
    let mut curves: Vec<NurbsCurve> = input
        .iter()
        .map(|curve| {
            NurbsCurve::new(
                curve.degree,
                curve.knots.clone(),
                curve.control_points.clone(),
            )
        })
        .collect::<Result<_, _>>()?;
    let closure_points = |curves: &[NurbsCurve]| -> Result<Vec<Vec3>, String> {
        let mut points = Vec::with_capacity(curves.len());
        for index in 0..curves.len() {
            let [start, end] = curves[index].domain()?;
            let next_start = curves[(index + 1) % curves.len()].domain()?[0];
            let point = curves[index].evaluate(start)?;
            if curves[index]
                .evaluate(end)?
                .sub(curves[(index + 1) % curves.len()].evaluate(next_start)?)
                .length()
                > TOLERANCE
            {
                return Err(format!("profile not closed at curve {index}"));
            }
            points.push(point);
        }
        Ok(points)
    };
    let mut points = closure_points(&curves)?;

    let radial_distance = |point: Vec3| {
        let delta = point.sub(axis_point);
        delta.sub(axis.scale(delta.dot(axis))).length()
    };
    // Rule C. A radius exactly at resolution must still produce a ring.
    // The input closure contract above is shared with full turns.
    let partial = flatten_radial && !scaled && partial_resolution::enabled();
    let resolution = if partial { Some(profile_resolution(&curves)?.r) } else { None };
    // A cutter derived from a blend inherits its stock's axis resolution.
    // Keep the profile's own plane and radial-line fit tests.
    let band = match resolution {
        Some(r) => source_r.filter(|v| v.is_finite() && *v > 0.).unwrap_or(r).next_down(),
        None => axis_band(&curves, scaled)?,
    };
    if crate::debug_flag!("BREP_REVOLVE_SCALE_TRACE") {
        let near = curves.iter().any(|curve| {
            let Ok([a, b]) = curve.domain() else { return false };
            (0..=24).any(|k| curve.evaluate(a + (b-a) * k as f64 / 24.0).is_ok_and(|p| {
                let r = radial_distance(p);
                r > band && r <= LEGACY_AXIS_BAND
            }))
        });
        eprintln!("revolve profile near={near}");
    }
    let mut radial = None;
    'outer: for curve in &curves {
        let [start, end] = curve.domain()?;
        for index in 0..=24 {
            let point = curve.evaluate(start + (end - start) * index as f64 / 24.0)?;
            let delta = point.sub(axis_point);
            let candidate = delta.sub(axis.scale(delta.dot(axis)));
            if candidate.length() > band {
                radial = Some(candidate.normalized()?);
                break 'outer;
            }
        }
    }
    let radial = radial.ok_or_else(|| "revolveSolid: profile touches the axis".to_string())?;
    let curve_on_axis = |curve: &NurbsCurve| -> Result<bool, String> {
        let [start, end] = curve.domain()?;
        for index in 0..=8 {
            if radial_distance(curve.evaluate(start + (end - start) * index as f64 / 8.0)?)
                > band
            {
                return Ok(false);
            }
        }
        Ok(true)
    };
    // A curve that touches the axis inside its span (a parabola or ellipse arc whose vertex
    // rests on it) is cut there, so the touch is a joint like any other vertex on the axis and the
    // solid touches itself at that point as a disc does. Only a curve the check below would refuse
    // for this touch is cut: the touch, refined to where the curve comes nearest the axis, must
    // lie within the tolerance and strictly inside the span.
    let mut cut = Vec::with_capacity(curves.len());
    // The input curve each profile curve comes from: both halves of a cut curve carry its name.
    let mut source = Vec::with_capacity(curves.len());
    for (input_index, curve) in curves.drain(..).enumerate() {
        let mut touch = None;
        if !curve_on_axis(&curve)? {
            let [start, end] = curve.domain()?;
            let step = (end - start) / 24.0;
            for index in 1..24 {
                let t = start + step * index as f64;
                // Keep the full search window. An interior tangency between
                // samples can be farther than the axis band at both samples.
                // Only the refined minimum decides whether to split.
                let candidate = if partial {
                    partial_resolution::minimum(&curve, t, step, radial_distance)?
                } else {
                    radial_distance(curve.evaluate(t)?) < LEGACY_AXIS_BAND
                };
                if candidate {
                    // Golden-section search for the nearest approach within a step either side.
                    let (mut lo, mut hi) = ((t - step).max(start), (t + step).min(end));
                    let ratio = 0.5 * (5f64.sqrt() - 1.0);
                    for _ in 0..80 {
                        let (x1, x2) = (hi - ratio * (hi - lo), lo + ratio * (hi - lo));
                        if radial_distance(curve.evaluate(x1)?) <= radial_distance(curve.evaluate(x2)?) {
                            hi = x2;
                        } else {
                            lo = x1;
                        }
                    }
                    let at = 0.5 * (lo + hi);
                    let margin = 1e-9 * (end - start);
                    if at > start + margin && at < end - margin && radial_distance(curve.evaluate(at)?) <= band {
                        touch = Some(at);
                    }
                    if !partial || touch.is_some() {
                        break;
                    }
                }
            }
        }
        match touch {
            Some(at) => {
                let (first, second) = curve.split(at)?;
                cut.push(first);
                cut.push(second);
                source.extend([input_index, input_index]);
            }
            None => {
                cut.push(curve);
                source.push(input_index);
            }
        }
    }
    curves = cut;
    points = closure_points(&curves)?;
    for curve in &curves {
        let [start, end] = curve.domain()?;
        let on_axis = curve_on_axis(curve)?;
        for index in 0..=24 {
            let point = curve.evaluate(start + (end - start) * index as f64 / 24.0)?;
            let delta = point.sub(axis_point);
            let in_plane_radial = delta.dot(radial);
            let off_plane = delta
                .sub(axis.scale(delta.dot(axis)))
                .sub(radial.scale(in_plane_radial))
                .length();
            if off_plane > resolution.unwrap_or(LEGACY_AXIS_BAND) {
                return Err("revolveSolid: profile not in a half-plane containing the axis".into());
            }
            if in_plane_radial < -band {
                return Err("revolveSolid: profile crosses the revolve axis".into());
            }
            if in_plane_radial < band && index != 0 && index != 24 && !on_axis {
                return Err(
                    "revolveSolid: profile may only touch the axis at boundary vertices or axis edges"
                        .into(),
                );
            }
        }
    }
    let mut input_indices: Vec<usize> = source;
    if signed_profile_area(&curves, axis_point, radial, axis)? < 0.0 {
        curves = curves
            .iter()
            .rev()
            .map(NurbsCurve::reversed)
            .collect::<Result<_, _>>()?;
        points = closure_points(&curves)?;
        input_indices.reverse();
    }
    let mut axis_points: Vec<bool> = points
        .iter()
        .map(|point| radial_distance(*point) <= band)
        .collect();
    let profile_size = points
        .iter()
        .fold(1.0f64, |size, point| size.max(point.sub(axis_point).length()));
    let exact_axis_points: Vec<bool> = points
        .iter()
        .map(|point| radial_distance(*point) <= 1e-12 * profile_size)
        .collect();
    if axis_points.iter().any(|flag| *flag) {
        let snapped: Vec<Vec3> = points
            .iter()
            .enumerate()
            .map(|(index, point)| {
                if axis_points[index] {
                    axis_point.add(axis.scale(point.sub(axis_point).dot(axis)))
                } else {
                    *point
                }
            })
            .collect();
        for index in 0..curves.len() {
            let next = (index + 1) % curves.len();
            if !axis_points[index] && !axis_points[next] {
                continue;
            }
            let mut control_points = curves[index].control_points.clone();
            if axis_points[index] {
                let weight = control_points[0].w;
                control_points[0] = Vec4::from_point(snapped[index], weight);
            }
            if axis_points[next] {
                let last = control_points.len() - 1;
                let weight = control_points[last].w;
                control_points[last] = Vec4::from_point(snapped[next], weight);
            }
            curves[index] = NurbsCurve::new(
                curves[index].degree,
                curves[index].knots.clone(),
                control_points,
            )?;
        }
        points = closure_points(&curves)?;
        axis_points = points
            .iter()
            .map(|point| radial_distance(*point) <= band)
            .collect();
    }
    // The closure test accepts a junction within TOLERANCE, and every builder
    // below reads a junction from both sides: face i trims at curve i's end,
    // face i+1 and the junction edge at curve i+1's start. A gap kept here is a
    // trim gap along the whole junction rim, and the shell does not close.
    // Hatch: `BREP_REVOLVE_WELD=0`.
    if brep_geometry::env_read::var("BREP_REVOLVE_WELD").as_deref() != Ok("0") && weld_junctions(&mut curves)? {
        points = closure_points(&curves)?;
    }
    let axis_curves = curves
        .iter()
        .map(curve_on_axis)
        .collect::<Result<Vec<_>, _>>()?;
    // A radial generatrix is a straight segment whose direction is
    // perpendicular to the axis: its two endpoints share an axial coordinate,
    // so the revolved patch is a flat disk/annulus sector (a plane), not a
    // cone.  Curves that lie ON the axis produce no side face and are excluded.
    let radial_of = |curves: &[NurbsCurve]| {
        curves
            .iter()
            .enumerate()
            .map(|(index, curve)| {
                if axis_curves[index] {
                    return Ok(false);
                }
                Ok(is_straight_radial(curve, axis, resolution.unwrap_or(TOLERANCE))?)
            })
            .collect::<Result<Vec<_>, String>>()
    };
    let by_r = flatten_radial && level_sweep::enabled();
    let mut radial_curves = if by_r {
        // A derived cutter is no finer than the stock it was read from.
        let mut r = profile_resolution(&curves)?.r;
        if drawn {
            r = level_sweep::drawn_precision(r);
        }
        let r = source_r.filter(|v| v.is_finite()).map_or(r, |stock| stock.max(r));
        level_sweep::level_curves(&curves, &axis_curves, axis_point, axis, r)?
    } else {
        radial_of(&curves)?
    };
    // Hatch: `BREP_REVOLVE_FLAT_RADIAL=0`.
    let flatten_radial = flatten_radial && brep_geometry::env_read::var("BREP_REVOLVE_FLAT_RADIAL").as_deref() != Ok("0");
    if flatten_radial && flatten_radial_generatrices(&mut curves, &radial_curves, axis_point, axis)? {
        points = closure_points(&curves)?;
        // By r, the edges found level are the ones just levelled.
        if !by_r {
            radial_curves = radial_of(&curves)?;
        }
    }
    Ok(RevolveProfile {
        curves,
        points,
        axis_points,
        axis_band: band,
        exact_axis_points,
        axis_curves,
        radial_curves,
        radial,
        axis,
        input_indices,
    })
}

/// True when `curve` is a straight, unit-weight line segment whose direction is
/// perpendicular to `axis` (a radial generatrix).  The threshold is a small
/// relative slope (~0.057 deg from perpendicular): it captures sketch-solver
/// noise on an intended flat cap without swallowing a genuine shallow cone.
fn is_straight_radial(curve: &NurbsCurve, axis: Vec3, tolerance: f64) -> Result<bool, String> {
    if curve.degree != 1 || curve.control_points.len() != 2 {
        return Ok(false);
    }
    let [start, end] = curve.domain()?;
    let p0 = curve.evaluate(start)?;
    let p1 = curve.evaluate(end)?;
    let direction = p1.sub(p0);
    let length = direction.length();
    if length <= tolerance {
        return Ok(false);
    }
    Ok(direction.dot(axis).abs() <= 1e-3 * length)
}

fn junction_curve(
    index: usize,
    surfaces: &[Option<NurbsSurface>],
    points: &[Vec3],
) -> Result<NurbsCurve, String> {
    if let Some(surface) = &surfaces[index] {
        return surface.iso_curve_v(surface.knots_v[surface.degree_v]);
    }
    let previous = (index + surfaces.len() - 1) % surfaces.len();
    if let Some(surface) = &surfaces[previous] {
        return surface.iso_curve_v(surface.knots_v[surface.knots_v.len() - 1 - surface.degree_v]);
    }
    make_line(points[index], points[index])
}

/// Build the PLANAR side face of a partial revolve whose generatrix is radial
/// (perpendicular to the axis): a flat disk/annulus sector.  The face carrier
/// is an affine `make_plane` — so it recognizes as a `Plane` (not a shallow
/// "cone"), reads planar in the app, and its boolean intersections take the
/// exact analytic path instead of the sliver-prone marcher.  The bounding
/// loop reuses the same edges as the revolution branch; only the surface and
/// its pcurves differ (the edges are projected into the plane's frame).
#[allow(clippy::too_many_arguments)]
fn radial_plane_face(
    profile: &RevolveProfile,
    index: usize,
    count: usize,
    origin: Vec3,
    revolution: &NurbsSurface,
    arc_curves: &[NurbsCurve],
    end_curves: &[NurbsCurve],
    arc_ids: &[u64],
    start_edge_ids: &[u64],
    end_edge_ids: &[u64],
    counter: &mut u64,
    name: Option<String>,
) -> Result<FaceRecord, String> {
    let axis = profile.axis;
    let a_start = profile.points[index].sub(origin).dot(axis);
    let a_end = profile.points[(index + 1) % count].sub(origin).dot(axis);
    let plane_center = origin.add(axis.scale(0.5 * (a_start + a_end)));
    let e1 = profile.radial;
    let e2 = axis.cross(e1);

    let next = (index + 1) % count;
    let boundary: [(NurbsCurve, u64, bool); 4] = [
        (arc_curves[index].clone(), arc_ids[index], true),
        (end_curves[index].clone(), end_edge_ids[index], true),
        (arc_curves[next].clone(), arc_ids[next], false),
        (profile.curves[index].clone(), start_edge_ids[index], false),
    ];

    let mut min1 = f64::INFINITY;
    let mut max1 = f64::NEG_INFINITY;
    let mut min2 = f64::INFINITY;
    let mut max2 = f64::NEG_INFINITY;
    for (curve, _, _) in &boundary {
        let [s, e] = curve.domain()?;
        for k in 0..=16 {
            let point = curve.evaluate(s + (e - s) * k as f64 / 16.0)?;
            let d = point.sub(plane_center);
            let c1 = d.dot(e1);
            let c2 = d.dot(e2);
            min1 = min1.min(c1);
            max1 = max1.max(c1);
            min2 = min2.min(c2);
            max2 = max2.max(c2);
        }
    }
    let padding = (max1 - min1).max(max2 - min2) * 0.05 + 1e-6;
    let width = max1 - min1 + 2.0 * padding;
    let height = max2 - min2 + 2.0 * padding;
    let corner = plane_center
        .add(e1.scale(min1 - padding))
        .add(e2.scale(min2 - padding));
    let plane = make_plane(corner, e1, e2, width, height)?;

    // Preserve the revolution carrier's outward orientation: the plane's
    // geometric normal is e1 x e2, so same_sense follows whether that agrees
    // with the revolution's normal at the patch midpoint.
    let [ru0, ru1] = revolution.domain_u()?;
    let [rv0, rv1] = revolution.domain_v()?;
    let rev_normal = revolution.normal((ru0 + ru1) * 0.5, (rv0 + rv1) * 0.5)?;
    let same_sense = rev_normal.dot(e1.cross(e2)) >= 0.0;

    let mut coedges = Vec::with_capacity(4);
    for (curve, edge_id, forward) in boundary {
        let mapped = curve_to_plane_parameters(&curve, corner, e1, e2)?;
        let pcurve = if forward { mapped } else { mapped.reversed()? };
        coedges.push(CoedgeRecord {
            id: next_id(counter),
            edge_id,
            forward,
            pcurve,
        });
    }
    let loop_id = next_id(counter);
    Ok(FaceRecord {
        id: next_id(counter),
        surface: plane,
        same_sense,
        loops: vec![LoopRecord {
            id: loop_id,
            coedges,
        }],
        name,
    })
}

/// Revolve a closed planar profile about an axis in its plane, by `angle`
/// radians in (0, 2π].
///
/// A profile segment straight and perpendicular to the axis sweeps a flat
/// face, and that face is a plane in the body: on a full turn a plane with no
/// seam, its loops its rim circles.
///
/// Bodies of a saved feature history are NOT built by this entry but by
/// [`revolve_profile_brep_seamed`]: the application's revolve feature, and
/// every kernel operation a feature reaches, keep the flat face of a full turn
/// on its revolution carrier, because the seam edge that carrier has is an
/// edge a saved reference may name and a plane has none. So the same profile
/// gives a plane here and a seamed rational face in a replayed model; the two
/// bodies are the same solid.
pub fn revolve_profile_brep(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
) -> Result<BrepSolid, String> {
    if let Some(message) = crate::profile_crossing::crossing_refusal("revolveSolid", input) {
        return Err(message);
    }
    revolve_profile_brep_named_with(input, axis_point, axis_direction, angle, &[], &[], true, None, false)
}

/// [`revolve_profile_brep`] with [`revolve_profile_brep_named`]'s names: the
/// same body, its faces named. `seamed`: [`revolve_profile_brep_seamed`]'s body.
#[doc(hidden)]
#[allow(clippy::too_many_arguments)]
pub fn revolve_profile_brep_labelled(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    side_names: &[Option<String>],
    cap_names: &[Option<String>],
    seamed: bool,
) -> Result<BrepSolid, String> {
    if !seamed {
        if let Some(message) = crate::profile_crossing::crossing_refusal("revolveSolid", input) {
            return Err(message);
        }
    }
    revolve_profile_brep_named_with(input, axis_point, axis_direction, angle, side_names, cap_names, !seamed, None, false)
}

/// Revolve with caller-supplied names.  `side_names` is aligned with the
/// INPUT curves; the kernel carries it through winding normalization and
/// axis-curve skips, which the caller cannot reconstruct from the emitted
/// face order.  `cap_names` is `[start_cap, end_cap]` for partial
/// revolutions.  Empty slices leave faces unnamed.
///
/// The profile is taken as DRAWN: known no better than the joints a sketch may
/// leave open, so on a partial turn an edge that close to square to the axis
/// sweeps a plane (`level_sweep::drawn_precision`). [`revolve_profile_brep`]
/// holds the profile to the kernel's own resolution.
pub fn revolve_profile_brep_named(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    side_names: &[Option<String>],
    cap_names: &[Option<String>],
) -> Result<BrepSolid, String> {
    revolve_profile_brep_named_with(input, axis_point, axis_direction, angle, side_names, cap_names, true, None, true)
}

/// [`revolve_profile_brep`] with a full turn's flat faces on the revolution
/// carrier (a rational net, not recognised as a plane, exported as a
/// B-spline surface), each with its seam edge, as every revolve built them
/// before the plane face. This is the entry saved models use: the seam is an
/// edge of the scene (`{face}|BOUNDARY[0]`) that a saved reference may name,
/// and a plane has none, so a replayed history must keep it. The feature
/// pipeline and every kernel operation a feature reaches build through this,
/// so the plane flat face never reaches them; call
/// [`revolve_profile_brep`] instead unless a body must keep that edge.
/// A partial turn is the same body through either entry.
pub fn revolve_profile_brep_seamed(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
) -> Result<BrepSolid, String> {
    revolve_cutter_seamed(input, axis_point, axis_direction, angle, None)
}

/// A derived cutter inherits the source solid's resolution on partial turns.
#[doc(hidden)]
pub fn revolve_cutter_seamed(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    source_r: Option<f64>,
) -> Result<BrepSolid, String> {
    revolve_profile_brep_named_with(input, axis_point, axis_direction, angle, &[], &[], false, source_r, false)
}

/// [`revolve_profile_brep_named`] as [`revolve_profile_brep_seamed`] builds.
pub fn revolve_profile_brep_named_seamed(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    side_names: &[Option<String>],
    cap_names: &[Option<String>],
) -> Result<BrepSolid, String> {
    revolve_profile_brep_named_with(input, axis_point, axis_direction, angle, side_names, cap_names, false, None, true)
}

#[allow(clippy::too_many_arguments)]
fn revolve_profile_brep_named_with(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    side_names: &[Option<String>],
    cap_names: &[Option<String>],
    flat_caps: bool,
    source_r: Option<f64>,
    drawn: bool,
) -> Result<BrepSolid, String> {
    if angle <= 1e-9 || angle > std::f64::consts::TAU + 1e-9 {
        return Err("revolveSolid: angle must be in (0, 2*PI]".into());
    }
    if !side_names.is_empty() && side_names.len() != input.len() {
        return Err(format!(
            "revolveSolid: {} side names for {} profile curves",
            side_names.len(),
            input.len()
        ));
    }
    let full_turn = angle > std::f64::consts::TAU - 1e-9;
    let mut timing = crate::loft_topology::ConstructionProfile::new("revolve");
    let prepared = prepare_profile(input, axis_point, axis_direction, !full_turn, source_r, drawn);
    timing.lap("profile");
    let built = prepared.and_then(|profile| {
        if full_turn {
            revolve_full(profile, axis_point, side_names, flat_caps)
        } else {
            revolve_partial(profile, axis_point, angle, side_names, cap_names)
        }
    });
    dump_revolve(input, axis_point, axis_direction, angle, &built);
    built
}

/// `BREP_REVOLVE_DUMP` names a directory. Every revolve then writes its input
/// profile, axis and angle, with the solid it built or its error, as
/// `<pid>-<serial>.json`, so a probe can rebuild the same inputs on another
/// kernel and read each shell's closure (`revolve_shell_probe dumped`).
fn dump_revolve(
    input: &[NurbsCurve],
    axis_point: Vec3,
    axis_direction: Vec3,
    angle: f64,
    built: &Result<BrepSolid, String>,
) {
    static SERIAL: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let Some(directory) = brep_geometry::env_read::var("BREP_REVOLVE_DUMP").ok().filter(|value| !value.is_empty()) else {
        return;
    };
    let serial = SERIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let record = serde_json::json!({
        "curves": input,
        "axis_point": axis_point,
        "axis_direction": axis_direction,
        "angle": angle,
        "solid": built.as_ref().ok(),
        "error": built.as_ref().err(),
    });
    let path = std::path::Path::new(&directory).join(format!("{}-{serial:05}.json", std::process::id()));
    if let Err(error) = std::fs::write(&path, record.to_string()) {
        eprintln!("BREP_REVOLVE_DUMP {}: {error}", path.display());
    }
}

fn side_name(
    profile: &RevolveProfile,
    curve_index: usize,
    side_names: &[Option<String>],
) -> Option<String> {
    profile
        .input_indices
        .get(curve_index)
        .and_then(|input_index| side_names.get(*input_index))
        .cloned()
        .flatten()
}

fn edges_by_id(edges: &[EdgeRecord], id: u64) -> Result<&EdgeRecord, String> {
    edges.iter().find(|edge| edge.id == id).ok_or_else(|| format!("revolveSolid: rim edge {id} was not built"))
}

/// The face a full turn sweeps from a generatrix that is straight and exactly
/// perpendicular to the axis: a flat disc or annulus, built on a `make_plane`
/// carrier as the partial turn builds it ([`radial_plane_face`]), so it IS a
/// plane in the body (recognised, exported as `PLANE`, intersected exactly)
/// instead of a rational revolution net that nothing recognises. Its loops
/// are its rim circles, each one closed edge, as a cylinder primitive's caps
/// are: the outer rim first, then the inner one; a rim at the axis is a point
/// and bounds nothing, so a disc has one loop. No seam runs across a plane.
///
/// `None` (the caller builds the revolution face as before) when the segment
/// has a slope past rounding — `is_straight_radial` admits one, and a plane
/// would stand off the rims by it — or when a pole edge this face would leave is
/// still run on by another face (`pole_free`).
///
/// Takes four ids from `counter` after the seam's, as the revolution face
/// takes its four coedge ids, so every later id of the body is the same
/// either way; the rim coedges keep the ids they had.
#[allow(clippy::too_many_arguments)]
fn full_turn_flat_cap(
    profile: &RevolveProfile,
    index: usize,
    origin: Vec3,
    revolution: &NurbsSurface,
    rims: [&NurbsCurve; 2],
    rim_ids: [u64; 2],
    pole_free: [bool; 2],
    counter: &mut u64,
    name: Option<String>,
) -> Result<Option<FaceRecord>, String> {
    let count = profile.curves.len();
    let next = (index + 1) % count;
    if !profile.radial_curves[index] || !pole_free[0] || !pole_free[1] {
        return Ok(None);
    }
    let axis = profile.axis;
    let ends = [profile.points[index], profile.points[next]];
    let axial = ends.map(|point| point.sub(origin).dot(axis));
    let radius = ends.map(|point| {
        let delta = point.sub(origin);
        delta.sub(axis.scale(delta.dot(axis))).length()
    });
    let at_axis = [profile.axis_points[index], profile.axis_points[next]];
    if at_axis[0] && at_axis[1] {
        return Ok(None);
    }
    let outer_radius = radius[0].max(radius[1]);
    // Flat to rounding (an axis that is not a coordinate axis leaves a few
    // ulps between the two ends); the plane sits at their mean.
    if (axial[0] - axial[1]).abs() > 1e-12 * (1.0 + outer_radius + axial[0].abs().max(axial[1].abs())) {
        return Ok(None);
    }
    let level = 0.5 * (axial[0] + axial[1]);
    let e1 = profile.radial;
    let e2 = axis.cross(e1);
    let padding = 2.0 * outer_radius * 0.05 + 1e-6;
    let half = outer_radius + padding;
    let corner = origin.add(axis.scale(level)).sub(e1.scale(half)).sub(e2.scale(half));
    let plane = make_plane(corner, e1, e2, 2.0 * half, 2.0 * half)?;
    // The outward side is the revolution face's own (it was `same_sense`).
    let [ru0, ru1] = revolution.domain_u()?;
    let [rv0, rv1] = revolution.domain_v()?;
    let same_sense = revolution.normal((ru0 + ru1) * 0.5, (rv0 + rv1) * 0.5)?.dot(e1.cross(e2)) >= 0.0;
    // the revolution face's coedge ids, in its order: start rim, seam, end rim, seam
    let ids = [next_id(counter), next_id(counter), next_id(counter), next_id(counter)];
    let loop_id = next_id(counter);
    let mut loops = Vec::with_capacity(2);
    // start rim forward, end rim reversed: the senses they had around the revolution face
    let mut rim_loops = [(0usize, true, ids[0], loop_id), (1usize, false, ids[2], ids[1])];
    if radius[1] > radius[0] {
        rim_loops.swap(0, 1);
    }
    for (rim, forward, coedge_id, id) in rim_loops {
        if at_axis[rim] {
            continue;
        }
        let mapped = curve_to_plane_parameters(rims[rim], corner, e1, e2)?;
        loops.push(LoopRecord {
            id,
            coedges: vec![CoedgeRecord {
                id: coedge_id,
                edge_id: rim_ids[rim],
                forward,
                pcurve: if forward { mapped } else { mapped.reversed()? },
            }],
        });
    }
    Ok(Some(FaceRecord {
        id: next_id(counter),
        surface: plane,
        same_sense,
        loops,
        name,
    }))
}

fn revolve_full(
    profile: RevolveProfile,
    origin: Vec3,
    side_names: &[Option<String>],
    flat_caps: bool,
) -> Result<BrepSolid, String> {
    let mut timing = crate::loft_topology::ConstructionProfile::new("revolve_full");
    let count = profile.curves.len();
    let surfaces: Vec<Option<NurbsSurface>> = profile
        .curves
        .iter()
        .enumerate()
        .map(|(index, curve)| {
            if profile.axis_curves[index] {
                Ok(None)
            } else {
                let built = make_revolution(origin, profile.axis, curve, std::f64::consts::TAU);
                // A straight side between two resolved rings is a frustum.
                // Curves also need the entire control hull clear of the axis
                // and a downstream imprint that preserves resolved rings.
                if built.is_err() && profile.axis_band < LEGACY_AXIS_BAND
                    && (is_segment(curve) || curved_ring::enabled())
                    && !profile.axis_points[index] && !profile.axis_points[(index + 1) % count]
                {
                    let bound = 2.0 * profile.axis_band;
                    if let Some(surface) = brep_geometry::surface::revolve_clear_of_axis(origin, profile.axis, curve, bound) {
                        return Ok(Some(surface));
                    }
                }
                // A side that ends on the axis and leaves it almost square to it.
                if built.is_err()
                    && (profile.axis_points[index] || profile.axis_points[(index + 1) % count])
                    && brep_geometry::surface::tangent_pole_on()
                {
                    if let Some(surface) = brep_geometry::surface::revolve_from_exact_pole(origin, profile.axis, curve) {
                        return Ok(Some(surface));
                    }
                }
                built.map(Some)
            }
        })
        .collect::<Result<_, String>>()?;
    timing.lap("surface");
    let mut vertices: Vec<VertexRecord> = profile
        .points
        .iter()
        .enumerate()
        .map(|(index, point)| VertexRecord {
            id: index as u64 + 1,
            point: *point,
        })
        .collect();
    let mut counter = 100_u64;
    let mut edges = Vec::new();
    let mut circle_ids = Vec::with_capacity(count);
    // The pole a face ENDS on: its own junction's, except at a PINCH — an
    // axis point with a revolved face on both sides (a horn torus's disc
    // touching the axis) — where the two fans meet only at the point. One
    // vertex and pole edge for both makes V-E+F-H odd and the body is
    // refused; the face ending there gets its own vertex and pole edge at the
    // same point, which is the manifold body (brep-bench geometry/horn-torus,
    // chamfer/cylinder-rim-to-point). A profile without a pinch is unchanged.
    let mut end_circle_ids = Vec::with_capacity(count);
    let mut end_vertex_ids: Vec<u64> = (0..count).map(|index| index as u64 + 1).collect();
    let mut next_vertex_id = count as u64 + 1;
    for index in 0..count {
        let curve = junction_curve(index, &surfaces, &profile.points)?;
        let [start, end] = curve.domain()?;
        let id = next_id(&mut counter);
        circle_ids.push(id);
        let previous = (index + count - 1) % count;
        let pinch = profile.axis_points[index]
            && profile.exact_axis_points[index]
            && !profile.axis_curves[index]
            && !profile.axis_curves[previous];
        if pinch {
            next_vertex_id += 1;
            let vertex_id = next_vertex_id;
            vertices.push(VertexRecord { id: vertex_id, point: profile.points[index] });
            let end_id = next_id(&mut counter);
            edges.push(EdgeRecord {
                id: end_id,
                curve: curve.clone(),
                t0: start,
                t1: end,
                start_vertex_id: vertex_id,
                end_vertex_id: vertex_id,
                degenerate: true,
                name: None,
            });
            end_circle_ids.push(end_id);
            end_vertex_ids[index] = vertex_id;
        } else {
            end_circle_ids.push(id);
        }
        edges.push(EdgeRecord {
            id,
            curve,
            t0: start,
            t1: end,
            start_vertex_id: index as u64 + 1,
            end_vertex_id: index as u64 + 1,
            degenerate: profile.axis_points[index],
            name: None,
        });
    }
    timing.lap("edges");
    let mut faces = Vec::new();
    for index in 0..count {
        if profile.axis_curves[index] {
            continue;
        }
        let curve = profile.curves[index].clone();
        let [start, end] = curve.domain()?;
        let seam_id = next_id(&mut counter);
        if flat_caps {
            let next = (index + 1) % count;
            let pinch_at = |at: usize| end_circle_ids[at] != circle_ids[at];
            if let Some(cap) = full_turn_flat_cap(
                &profile,
                index,
                origin,
                surfaces[index].as_ref().unwrap(),
                [&edges_by_id(&edges, circle_ids[index])?.curve, &edges_by_id(&edges, end_circle_ids[next])?.curve],
                [circle_ids[index], end_circle_ids[next]],
                // A pole edge is left out of the cap; it may go only when no
                // other face runs on it: the neighbour there is an axis curve
                // (no face), or the point is a pinch with a pole edge per face.
                [
                    !profile.axis_points[index] || profile.axis_curves[(index + count - 1) % count] || pinch_at(index),
                    !profile.axis_points[next] || profile.axis_curves[next] || pinch_at(next),
                ],
                &mut counter,
                side_name(&profile, index, side_names),
            )? {
                faces.push(cap);
                continue;
            }
        }
        edges.push(EdgeRecord {
            id: seam_id,
            curve,
            t0: start,
            t1: end,
            start_vertex_id: index as u64 + 1,
            end_vertex_id: end_vertex_ids[(index + 1) % count],
            degenerate: false,
            name: None,
        });
        let coedges = vec![
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: circle_ids[index],
                forward: true,
                pcurve: parameter_line(0.0, start, 1.0, start)?,
            },
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: seam_id,
                forward: true,
                pcurve: parameter_line(1.0, start, 1.0, end)?,
            },
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: end_circle_ids[(index + 1) % count],
                forward: false,
                pcurve: parameter_line(1.0, end, 0.0, end)?,
            },
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: seam_id,
                forward: false,
                pcurve: parameter_line(0.0, end, 0.0, start)?,
            },
        ];
        let loop_id = next_id(&mut counter);
        faces.push(FaceRecord {
            id: next_id(&mut counter),
            surface: surfaces[index].clone().unwrap(),
            same_sense: true,
            loops: vec![LoopRecord {
                id: loop_id,
                coedges,
            }],
            name: side_name(&profile, index, side_names),
        });
    }
    if flat_caps {
        // A flat cap runs on no seam and no pole edge: what it leaves unused goes.
        let used: std::collections::HashSet<u64> =
            faces.iter().flat_map(|face| &face.loops).flat_map(|l| &l.coedges).map(|coedge| coedge.edge_id).collect();
        if edges.iter().any(|edge| !used.contains(&edge.id)) {
            edges.retain(|edge| used.contains(&edge.id));
            let ends: std::collections::HashSet<u64> =
                edges.iter().flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id]).collect();
            vertices.retain(|vertex| ends.contains(&vertex.id));
        }
    }
    let solid = BrepSolid {
        mass_properties_cache: Default::default(),
        cells: Default::default(),
        id: next_id(&mut counter),
        vertices,
        edges,
        shells: vec![ShellRecord {
            id: next_id(&mut counter),
            faces,
        }],
        genus: if profile.axis_points.iter().any(|flag| *flag) {
            0
        } else {
            1
        },
        kind: crate::BodyKind::Solid,
    };
    timing.lap("topology_pcurves");
    let issues = solid.validate();
    timing.lap("validation");
    if issues.is_empty() {
        Ok(solid)
    } else {
        Err(format!("Rust full revolution is invalid: {issues:?}"))
    }
}

fn revolve_partial(
    profile: RevolveProfile,
    origin: Vec3,
    angle: f64,
    side_names: &[Option<String>],
    cap_names: &[Option<String>],
) -> Result<BrepSolid, String> {
    let mut timing = crate::loft_topology::ConstructionProfile::new("revolve_partial");
    let count = profile.curves.len();
    let end_curves: Vec<NurbsCurve> = profile
        .curves
        .iter()
        .map(|curve| rotate_curve(curve, origin, profile.axis, angle))
        .collect::<Result<_, _>>()?;
    let surfaces: Vec<Option<NurbsSurface>> = profile
        .curves
        .iter()
        .enumerate()
        .map(|(index, curve)| {
            if profile.axis_curves[index] {
                Ok(None)
            } else {
                make_revolution(origin, profile.axis, curve, angle)
                    .or_else(|error| partial_resolution::clear_surface(&profile, index, origin, angle).ok_or(error))
                    .map(Some)
            }
        })
        .collect::<Result<_, String>>()?;
    timing.lap("surface");
    let mut vertices = Vec::new();
    let mut start_vertex_ids = Vec::with_capacity(count);
    let mut end_vertex_ids = Vec::with_capacity(count);
    let mut counter = 100_u64;
    for point in &profile.points {
        let id = next_id(&mut counter);
        start_vertex_ids.push(id);
        vertices.push(VertexRecord { id, point: *point });
    }
    for index in 0..count {
        if profile.axis_points[index] {
            end_vertex_ids.push(start_vertex_ids[index]);
        } else {
            let id = next_id(&mut counter);
            end_vertex_ids.push(id);
            vertices.push(VertexRecord {
                id,
                point: rotate_point(profile.points[index], origin, profile.axis, angle),
            });
        }
    }

    let mut edges = Vec::new();
    let mut arc_ids = Vec::with_capacity(count);
    let mut arc_curves = Vec::with_capacity(count);
    for index in 0..count {
        let curve = junction_curve(index, &surfaces, &profile.points)?;
        let [start, end] = curve.domain()?;
        let id = next_id(&mut counter);
        arc_ids.push(id);
        arc_curves.push(curve.clone());
        edges.push(EdgeRecord {
            id,
            curve,
            t0: start,
            t1: end,
            start_vertex_id: start_vertex_ids[index],
            end_vertex_id: end_vertex_ids[index],
            degenerate: profile.axis_points[index],
            name: None,
        });
    }
    let mut start_edge_ids = Vec::with_capacity(count);
    let mut end_edge_ids = Vec::with_capacity(count);
    for index in 0..count {
        let [start, end] = profile.curves[index].domain()?;
        let start_id = next_id(&mut counter);
        start_edge_ids.push(start_id);
        edges.push(EdgeRecord {
            id: start_id,
            curve: profile.curves[index].clone(),
            t0: start,
            t1: end,
            start_vertex_id: start_vertex_ids[index],
            end_vertex_id: start_vertex_ids[(index + 1) % count],
            degenerate: false,
            name: None,
        });
        if profile.axis_curves[index] {
            end_edge_ids.push(start_id);
        } else {
            let end_id = next_id(&mut counter);
            end_edge_ids.push(end_id);
            edges.push(EdgeRecord {
                id: end_id,
                curve: end_curves[index].clone(),
                t0: start,
                t1: end,
                start_vertex_id: end_vertex_ids[index],
                end_vertex_id: end_vertex_ids[(index + 1) % count],
                degenerate: false,
                name: None,
            });
        }
    }

    timing.lap("edges");
    let mut faces = Vec::new();
    for index in 0..count {
        if profile.axis_curves[index] {
            continue;
        }
        if profile.radial_curves[index] {
            faces.push(radial_plane_face(
                &profile,
                index,
                count,
                origin,
                surfaces[index].as_ref().unwrap(),
                &arc_curves,
                &end_curves,
                &arc_ids,
                &start_edge_ids,
                &end_edge_ids,
                &mut counter,
                side_name(&profile, index, side_names),
            )?);
            continue;
        }
        let [start, end] = profile.curves[index].domain()?;
        let coedges = vec![
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: arc_ids[index],
                forward: true,
                pcurve: parameter_line(0.0, start, 1.0, start)?,
            },
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: end_edge_ids[index],
                forward: true,
                pcurve: parameter_line(1.0, start, 1.0, end)?,
            },
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: arc_ids[(index + 1) % count],
                forward: false,
                pcurve: parameter_line(1.0, end, 0.0, end)?,
            },
            CoedgeRecord {
                id: next_id(&mut counter),
                edge_id: start_edge_ids[index],
                forward: false,
                pcurve: parameter_line(0.0, end, 0.0, start)?,
            },
        ];
        let loop_id = next_id(&mut counter);
        faces.push(FaceRecord {
            id: next_id(&mut counter),
            surface: surfaces[index].clone().unwrap(),
            same_sense: true,
            loops: vec![LoopRecord {
                id: loop_id,
                coedges,
            }],
            name: side_name(&profile, index, side_names),
        });
    }

    let mut min_radial = f64::INFINITY;
    let mut max_radial = f64::NEG_INFINITY;
    let mut min_axis = f64::INFINITY;
    let mut max_axis = f64::NEG_INFINITY;
    for curve in &profile.curves {
        let [start, end] = curve.domain()?;
        for index in 0..=24 {
            let delta = curve
                .evaluate(start + (end - start) * index as f64 / 24.0)?
                .sub(origin);
            let radial = delta.dot(profile.radial);
            let axial = delta.dot(profile.axis);
            min_radial = min_radial.min(radial);
            max_radial = max_radial.max(radial);
            min_axis = min_axis.min(axial);
            max_axis = max_axis.max(axial);
        }
    }
    let padding = (max_radial - min_radial).max(max_axis - min_axis) * 0.05 + 1e-6;
    let width = max_radial - min_radial + 2.0 * padding;
    let height = max_axis - min_axis + 2.0 * padding;
    let start_origin = origin
        .add(profile.radial.scale(min_radial - padding))
        .add(profile.axis.scale(min_axis - padding));
    let mut start_coedges = Vec::with_capacity(count);
    for index in 0..count {
        start_coedges.push(CoedgeRecord {
            id: next_id(&mut counter),
            edge_id: start_edge_ids[index],
            forward: true,
            pcurve: curve_to_plane_parameters(
                &profile.curves[index],
                start_origin,
                profile.radial,
                profile.axis,
            )?,
        });
    }
    let start_loop_id = next_id(&mut counter);
    faces.push(FaceRecord {
        id: next_id(&mut counter),
        surface: make_plane(start_origin, profile.radial, profile.axis, width, height)?,
        same_sense: true,
        loops: vec![LoopRecord {
            id: start_loop_id,
            coedges: start_coedges,
        }],
        name: cap_names.first().cloned().flatten(),
    });

    let end_radial = rotate_point(origin.add(profile.radial), origin, profile.axis, angle)
        .sub(origin)
        .normalized()?;
    let end_origin = origin
        .add(end_radial.scale(min_radial - padding))
        .add(profile.axis.scale(min_axis - padding));
    let mut end_coedges = Vec::with_capacity(count);
    for index in (0..count).rev() {
        end_coedges.push(CoedgeRecord {
            id: next_id(&mut counter),
            edge_id: end_edge_ids[index],
            forward: false,
            pcurve: curve_to_plane_parameters(
                &end_curves[index],
                end_origin,
                profile.axis,
                end_radial,
            )?
            .reversed()?,
        });
    }
    let end_loop_id = next_id(&mut counter);
    faces.push(FaceRecord {
        id: next_id(&mut counter),
        surface: make_plane(end_origin, profile.axis, end_radial, height, width)?,
        same_sense: true,
        loops: vec![LoopRecord {
            id: end_loop_id,
            coedges: end_coedges,
        }],
        name: cap_names.get(1).cloned().flatten(),
    });

    let solid = BrepSolid {
        mass_properties_cache: Default::default(),
        cells: Default::default(),
        id: next_id(&mut counter),
        vertices,
        edges,
        shells: vec![ShellRecord {
            id: next_id(&mut counter),
            faces,
        }],
        genus: 0,
        kind: crate::BodyKind::Solid,
    };
    timing.lap("topology_pcurves");
    let issues = solid.validate();
    timing.lap("validation");
    if issues.is_empty() {
        Ok(solid)
    } else {
        Err(format!("Rust partial revolution is invalid: {issues:?}"))
    }
}

