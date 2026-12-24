use super::*;

pub(super) fn translated_curve(curve: &NurbsCurve, delta: Vec3) -> Result<NurbsCurve, KernelRefusal> {
    NurbsCurve::new(
        curve.degree,
        curve.knots.clone(),
        curve
            .control_points
            .iter()
            .map(|point| Vec4 {
                x: point.x + point.w * delta.x,
                y: point.y + point.w * delta.y,
                z: point.z + point.w * delta.z,
                w: point.w,
            })
            .collect(),
    )
    .or_refuse(KernelStage::Fragment, "curve_new")
}

pub fn profile_area(
    curves: &[NurbsCurve],
    origin: Vec3,
    x_axis: Vec3,
    y_axis: Vec3,
) -> Result<f64, String> {
    let mut area = 0.0;
    for curve in curves {
        let [start, end] = curve.domain()?;
        let mut previous = curve.evaluate(start)?;
        for index in 1..=64 {
            let point = curve.evaluate(start + (end - start) * index as f64 / 64.0)?;
            let a = previous.sub(origin);
            let b = point.sub(origin);
            area += 0.5 * (a.dot(x_axis) * b.dot(y_axis) - b.dot(x_axis) * a.dot(y_axis));
            previous = point;
        }
    }
    Ok(area)
}

/// `BREP_EXTRUDE_ONE_CONIC_WALL` (default on, `=0` off; `=check` builds both
/// and prints an `extrude.one_conic_wall DISAGREE` line where their volume or
/// area differ, the per-curve walls returned): a profile whose one loop is
/// arcs of one and the same conic, joined smoothly all round (an ellipse given
/// as its four quarters; a circle keeps its arcs), is extruded as that one closed curve, so its side is
/// one face closed on a seam, as the side of the same ellipse given whole is.
/// Faces that meet smoothly along an arc of one conic are one face.
fn one_conic_wall_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_EXTRUDE_ONE_CONIC_WALL", true)
}

pub fn extrude_profile_brep(
    input_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
) -> Result<BrepSolid, KernelRefusal> {
    extrude_profile_brep_in(one_conic_wall_mode(), input_curves, direction, distance)
}

/// [`extrude_profile_brep`] with a wall for each input curve, whatever
/// `BREP_EXTRUDE_ONE_CONIC_WALL` says: for a caller that names each wall after
/// the profile edge it came from (the feature pipeline's per-edge wall names,
/// sheet-metal side walls, which never merge), so those names and counts stay
/// as they were.
pub fn extrude_profile_brep_per_curve(
    input_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
) -> Result<BrepSolid, KernelRefusal> {
    extrude_profile_brep_in(crate::env_read::Mode::Off, input_curves, direction, distance)
}

/// [`extrude_profile_brep`] in the [`one_conic_wall_mode`] `mode`.
pub(super) fn extrude_profile_brep_in(
    mode: crate::env_read::Mode,
    input_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
) -> Result<BrepSolid, KernelRefusal> {
    crate::profile_bands::repair::profile(input_curves, true, |input_curves| {
        extrude_profile_brep_in_original(mode, input_curves, direction, distance)
    })
}

fn extrude_profile_brep_in_original(
    mode: crate::env_read::Mode,
    input_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
) -> Result<BrepSolid, KernelRefusal> {
    let mut checked = None;
    if mode != crate::env_read::Mode::Off && input_curves.len() >= 2 && distance.abs() > 1e-12 {
        if let Some(joined) = one_conic_loop(input_curves) {
            let refusal = crate::profile_crossing::crossing_refusal("extrudeSolid", input_curves);
            let clear = refusal.is_none();
            if crate::profile_crossing::fast_enabled() {
                checked = Some(refusal);
            }
            if clear {
                if let Ok(Some(prism)) = crate::closed_curves::extrude_closed_curve(&joined, direction, distance) {
                    if mode == crate::env_read::Mode::On {
                        return Ok(prism);
                    }
                    let split = extrude_profile_brep_curves(input_curves, direction, distance, checked)?;
                    let read = |body: &BrepSolid| crate::solid_mass_properties(body).ok().map(|props| (props.volume, props.surface_area));
                    match (read(&prism), read(&split)) {
                        (Some((v1, a1)), Some((v0, a0))) if (v1 - v0).abs() <= 1e-9 * v0.abs().max(1.0) && (a1 - a0).abs() <= 1e-9 * a0.abs().max(1.0) => {}
                        (one, split_reading) => eprintln!("extrude.one_conic_wall DISAGREE: one wall {one:?}, per-curve walls {split_reading:?}"),
                    }
                    return Ok(split);
                }
            }
        }
    }
    extrude_profile_brep_curves(input_curves, direction, distance, checked)
}

/// The loop `curves` as one closed curve ([`one_conic_wall_mode`]) when each is
/// one rational quadratic span, each starts where the one before ends with its
/// tangent in the same direction, the last ends where the first starts, and all
/// lie in one plane on one conic; else `None`. The poles and weights are the
/// arcs' own (each span's end weights brought to 1, which leaves its points as
/// they are), joined at double knots: the curve is the loop point for point.
fn one_conic_loop(curves: &[NurbsCurve]) -> Option<NurbsCurve> {
    let mut spans: Vec<[Vec4; 3]> = Vec::with_capacity(curves.len());
    for curve in curves {
        if curve.degree != 2 || curve.control_points.len() != 3 {
            return None;
        }
        let [a, b, c] = [curve.control_points[0], curve.control_points[1], curve.control_points[2]];
        if !(a.w > 0.0 && b.w > 0.0 && c.w > 0.0) {
            return None;
        }
        // standard form: end weights 1, the middle weight w1 / sqrt(w0 w2)
        let point = |pole: Vec4| Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w);
        let w = b.w / (a.w * c.w).sqrt();
        let [pa, pb, pc] = [point(a), point(b), point(c)];
        spans.push([
            Vec4 { x: pa.x, y: pa.y, z: pa.z, w: 1.0 },
            Vec4 { x: pb.x * w, y: pb.y * w, z: pb.z * w, w },
            Vec4 { x: pc.x, y: pc.y, z: pc.z, w: 1.0 },
        ]);
    }
    let point = |pole: Vec4| Vec3::new(pole.x / pole.w, pole.y / pole.w, pole.z / pole.w);
    let all: Vec<Vec3> = spans.iter().flat_map(|span| span.iter().map(|pole| point(*pole))).collect();
    let centre = all.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, p| sum.add(*p)).scale(1.0 / all.len() as f64);
    let size = all.iter().map(|p| p.sub(centre).length()).fold(0.0, f64::max);
    if !(size > 0.0) {
        return None;
    }
    let tol = 1e-9 * size;
    for (index, span) in spans.iter().enumerate() {
        let next = &spans[(index + 1) % spans.len()];
        let (end, start) = (point(span[2]), point(next[0]));
        if end.sub(start).length() > tol {
            return None;
        }
        let into = end.sub(point(span[1])).normalized().ok()?;
        let out = point(next[1]).sub(start).normalized().ok()?;
        if into.cross(out).length() > 1e-9 || into.dot(out) <= 0.0 {
            return None;
        }
    }
    // the plane, from the first span (its apex off its chord)
    let [p0, p1, p2] = [point(spans[0][0]), point(spans[0][1]), point(spans[0][2])];
    let e1 = p2.sub(p0).normalized().ok()?;
    let normal = e1.cross(p1.sub(p0)).normalized().ok()?;
    let e2 = normal.cross(e1);
    if all.iter().any(|p| p.sub(centre).dot(normal).abs() > tol) {
        return None;
    }
    // the conic through five points of the first span, in the plane, scaled to unit size
    let flat = |p: Vec3| {
        let d = p.sub(centre);
        (d.dot(e1) / size, d.dot(e2) / size)
    };
    let row = |(x, y): (f64, f64)| [x * x, x * y, y * y, x, y, 1.0];
    let on_span = |span: &[Vec4; 3], t: f64| {
        let basis = [(1.0 - t) * (1.0 - t), 2.0 * t * (1.0 - t), t * t];
        let mut sum = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
        for (pole, b) in span.iter().zip(basis) {
            sum = Vec4 { x: sum.x + pole.x * b, y: sum.y + pole.y * b, z: sum.z + pole.z * b, w: sum.w + pole.w * b };
        }
        point(sum)
    };
    let rows: Vec<[f64; 6]> = [0.0, 0.25, 0.5, 0.75, 1.0].iter().map(|t| row(flat(on_span(&spans[0], *t)))).collect();
    let conic = null_vector(&rows)?;
    let norm = conic.iter().map(|c| c * c).sum::<f64>().sqrt();
    if !(norm > 0.0) {
        return None;
    }
    // A circle keeps its arcs: the kernel's own cutters and slabs are built
    // on circles given in pieces, and a whole circle is already one curve.
    if (conic[0] - conic[2]).abs() <= 1e-9 * norm && conic[1].abs() <= 1e-9 * norm {
        return None;
    }
    for span in &spans {
        for t in [0.125, 0.375, 0.5, 0.625, 0.875] {
            let (x, y) = flat(on_span(span, t));
            let value: f64 = row((x, y)).iter().zip(conic.iter()).map(|(a, b)| a * b).sum();
            let gradient = ((2.0 * conic[0] * x + conic[1] * y + conic[3]).powi(2) + (conic[1] * x + 2.0 * conic[2] * y + conic[4]).powi(2)).sqrt();
            if !(gradient > 1e-12 * norm) || (value / gradient).abs() > 1e-9 {
                return None;
            }
        }
    }
    let mut poles = vec![spans[0][0]];
    for span in &spans {
        poles.push(span[1]);
        poles.push(span[2]);
    }
    let n = spans.len();
    let mut knots = vec![0.0; 3];
    for i in 1..n {
        knots.push(i as f64);
        knots.push(i as f64);
    }
    knots.extend([n as f64; 3]);
    NurbsCurve::new(2, knots, poles).ok()
}

/// A vector orthogonal to the five rows (the conic through five points): the
/// signed 5x5 minors, `None` when the rows do not fix one.
fn null_vector(rows: &[[f64; 6]]) -> Option<[f64; 6]> {
    if rows.len() != 5 {
        return None;
    }
    let mut out = [0.0; 6];
    for skip in 0..6 {
        let mut m: Vec<[f64; 5]> = rows
            .iter()
            .map(|row| {
                let mut r = [0.0; 5];
                let mut k = 0;
                for (j, value) in row.iter().enumerate() {
                    if j != skip {
                        r[k] = *value;
                        k += 1;
                    }
                }
                r
            })
            .collect();
        let mut det = 1.0;
        for col in 0..5 {
            let pivot = (col..5).max_by(|a, b| m[*a][col].abs().total_cmp(&m[*b][col].abs()))?;
            if m[pivot][col] == 0.0 {
                det = 0.0;
                break;
            }
            if pivot != col {
                m.swap(pivot, col);
                det = -det;
            }
            det *= m[col][col];
            for r in col + 1..5 {
                let f = m[r][col] / m[col][col];
                for c in col..5 {
                    m[r][c] -= f * m[col][c];
                }
            }
        }
        out[skip] = if skip % 2 == 0 { det } else { -det };
    }
    out.iter().any(|c| *c != 0.0).then_some(out)
}

fn extrude_profile_brep_curves(
    input_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
    checked: Option<Option<String>>,
) -> Result<BrepSolid, KernelRefusal> {
    if let Some(message) = checked.unwrap_or_else(|| crate::profile_crossing::crossing_refusal("extrudeSolid", input_curves)) {
        return Err(KernelRefusal::input(KernelStage::Collect, "profile_crossing", message));
    }
    // one closed curve (an ellipse, a periodic spline) is a profile by itself: its prism's side
    // is one face closed on a seam
    if let [closed] = input_curves {
        if distance.abs() > 1e-12 {
            if let Some(prism) = crate::closed_curves::extrude_closed_curve(closed, direction, distance)? {
                return Ok(prism);
            }
        }
    }
    let mut profile = crate::loft_topology::ConstructionProfile::new("extrude");
    if input_curves.len() < 2 {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "profile_count",
            "profile needs at least 2 curves",
        ));
    }
    if distance.abs() <= 1e-12 {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "distance",
            "extrudeSolid: distance must be non-zero",
        ));
    }
    let displacement = direction
        .normalized()
        .or_input(KernelStage::Collect, "direction")?
        .scale(distance);
    let tolerance = 1e-6;
    let mut curves: Vec<NurbsCurve> = input_curves
        .iter()
        .map(|curve| {
            NurbsCurve::new(
                curve.degree,
                curve.knots.clone(),
                curve.control_points.clone(),
            )
        })
        .collect::<Result<_, _>>().or_refuse(KernelStage::Fragment, "collect")?;

    let mut samples = Vec::new();
    for (index, curve) in curves.iter().enumerate() {
        let [start, end] = curve.domain().or_refuse(KernelStage::Fragment, "domain")?;
        let next = &curves[(index + 1) % curves.len()];
        let next_start = next.domain().or_refuse(KernelStage::Fragment, "domain")?[0];
        if curve
            .evaluate(end).or_refuse(KernelStage::Fragment, "evaluate")?
            .sub(next.evaluate(next_start).or_refuse(KernelStage::Fragment, "evaluate")?)
            .length()
            > tolerance
        {
            return Err(KernelRefusal::input(
                KernelStage::Collect,
                "profile_closed",
                format!("profile not closed at curve {index}"),
            ));
        }
        for sample in 0..16 {
            samples.push(curve.evaluate(start + (end - start) * sample as f64 / 16.0).or_refuse(KernelStage::Fragment, "evaluate")?);
        }
    }
    let mut normal = crate::polygon::newell_normal(&samples);
    // A zero Newell normal is a profile with no enclosed area: the caller's.
    normal = normal.normalized().map_err(|_| {
        KernelRefusal::input(
            KernelStage::Collect,
            "profile_area",
            "extrudeSolid: the profile encloses no area (its loop is degenerate, or its lobes turn opposite ways and cancel), so it bounds no region",
        )
    })?;
    if normal.dot(displacement) < 0.0 {
        normal = normal.scale(-1.0);
    }
    if normal.dot(displacement.normalized().or_refuse(KernelStage::Fragment, "normalized")?).abs() < 0.1 {
        return Err(KernelRefusal::input(
            KernelStage::Classify,
            "sliver",
            "extrudeSolid: sweep direction is nearly parallel to profile plane",
        ));
    }
    let origin = samples[0];
    if samples
        .iter()
        .any(|point| point.sub(origin).dot(normal).abs() > tolerance * 100.0)
    {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "profile_planar",
            "extrudeSolid: profile is not planar",
        ));
    }
    let x_axis = normal.perpendicular().or_refuse(KernelStage::Fragment, "perpendicular")?;
    let y_axis = normal.cross(x_axis).normalized().or_refuse(KernelStage::Fragment, "normalized")?;
    let reversed_winding = profile_area(&curves, origin, x_axis, y_axis).or_refuse(KernelStage::Fragment, "profile_area")? < 0.0;
    if reversed_winding {
        curves = curves
            .iter()
            .rev()
            .map(NurbsCurve::reversed)
            .collect::<Result<_, _>>().or_refuse(KernelStage::Fragment, "collect")?;
    }

    profile.lap("profile");
    let count = curves.len();
    let points: Vec<Vec3> = curves
        .iter()
        .map(|curve| curve.domain().and_then(|domain| curve.evaluate(domain[0])))
        .collect::<Result<_, _>>().or_refuse(KernelStage::Fragment, "collect")?;
    let mut vertices = Vec::with_capacity(count * 2);
    for (index, point) in points.iter().enumerate() {
        vertices.push(VertexRecord {
            id: index as u64 + 1,
            point: *point,
        });
    }
    for (index, point) in points.iter().enumerate() {
        vertices.push(VertexRecord {
            id: (count + index) as u64 + 1,
            point: point.add(displacement),
        });
    }

    let mut edges = Vec::with_capacity(count * 3);
    for (index, curve) in curves.iter().enumerate() {
        let [start, end] = curve.domain().or_refuse(KernelStage::Fragment, "domain")?;
        edges.push(EdgeRecord {
            id: 10 + index as u64,
            curve: curve.clone(),
            t0: start,
            t1: end,
            start_vertex_id: index as u64 + 1,
            end_vertex_id: ((index + 1) % count) as u64 + 1,
            degenerate: false,
            name: None,
        });
        edges.push(EdgeRecord {
            id: 10 + count as u64 + index as u64,
            curve: translated_curve(curve, displacement)?,
            t0: start,
            t1: end,
            start_vertex_id: (count + index) as u64 + 1,
            end_vertex_id: (count + (index + 1) % count) as u64 + 1,
            degenerate: false,
            name: None,
        });
        edges.push(EdgeRecord {
            id: 10 + 2 * count as u64 + index as u64,
            curve: make_line(points[index], points[index].add(displacement)).or_refuse(KernelStage::Fragment, "make_line")?,
            t0: 0.0,
            t1: 1.0,
            start_vertex_id: index as u64 + 1,
            end_vertex_id: (count + index) as u64 + 1,
            degenerate: false,
            name: None,
        });
    }

    profile.lap("edges");
    let mut next_id = 1000_u64;
    let mut faces = Vec::with_capacity(count + 2);
    for (index, curve) in curves.iter().enumerate() {
        let [start, end] = curve.domain().or_refuse(KernelStage::Fragment, "domain")?;
        let coedges = vec![
            CoedgeRecord {
                id: next_id,
                edge_id: 10 + index as u64,
                forward: true,
                pcurve: parameter_line(start, 0.0, end, 0.0).or_refuse(KernelStage::Fragment, "parameter_line")?,
            },
            CoedgeRecord {
                id: next_id + 1,
                edge_id: 10 + 2 * count as u64 + ((index + 1) % count) as u64,
                forward: true,
                pcurve: parameter_line(end, 0.0, end, 1.0).or_refuse(KernelStage::Fragment, "parameter_line")?,
            },
            CoedgeRecord {
                id: next_id + 2,
                edge_id: 10 + count as u64 + index as u64,
                forward: false,
                pcurve: parameter_line(end, 1.0, start, 1.0).or_refuse(KernelStage::Fragment, "parameter_line")?,
            },
            CoedgeRecord {
                id: next_id + 3,
                edge_id: 10 + 2 * count as u64 + index as u64,
                forward: false,
                pcurve: parameter_line(start, 1.0, start, 0.0).or_refuse(KernelStage::Fragment, "parameter_line")?,
            },
        ];
        next_id += 4;
        faces.push(FaceRecord {
            id: next_id + 1,
            surface: make_extrusion(curve, displacement).or_refuse(KernelStage::Fragment, "make_extrusion")?,
            same_sense: true,
            loops: vec![LoopRecord {
                id: next_id,
                coedges,
            }],
            name: None,
        });
        next_id += 2;
    }
    if reversed_winding {
        // The winding normalization reversed the curve loop above.  Callers
        // name side faces by INPUT-curve order (the app stamps names onto
        // kernel faces in listed order), so a silently reordered face list
        // permutes every wall name — an arc's wall ends up carrying a
        // neighboring line's name.  Emit side faces in input order.
        faces.reverse();
    }

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for point in &samples {
        let delta = point.sub(origin);
        min_x = min_x.min(delta.dot(x_axis));
        max_x = max_x.max(delta.dot(x_axis));
        min_y = min_y.min(delta.dot(y_axis));
        max_y = max_y.max(delta.dot(y_axis));
    }
    let padding = (max_x - min_x).max(max_y - min_y) * 0.05 + 1e-6;
    let width = max_x - min_x + 2.0 * padding;
    let height = max_y - min_y + 2.0 * padding;
    let bottom_origin = origin
        .add(x_axis.scale(min_x - padding))
        .add(y_axis.scale(min_y - padding));
    let mut bottom_coedges = Vec::with_capacity(count);
    for index in (0..count).rev() {
        bottom_coedges.push(CoedgeRecord {
            id: next_id,
            edge_id: 10 + index as u64,
            forward: false,
            pcurve: curve_to_plane_parameters(&curves[index], bottom_origin, x_axis, y_axis).or_refuse(KernelStage::Fragment, "plane_parameters")?
                .reversed().or_refuse(KernelStage::Fragment, "reversed")?,
        });
        next_id += 1;
    }
    faces.push(FaceRecord {
        id: next_id + 1,
        surface: make_plane(bottom_origin, x_axis, y_axis, width, height).or_refuse(KernelStage::Fragment, "make_plane")?,
        same_sense: false,
        loops: vec![LoopRecord {
            id: next_id,
            coedges: bottom_coedges,
        }],
        name: None,
    });
    next_id += 2;

    let top_origin = bottom_origin.add(displacement);
    let mut top_coedges = Vec::with_capacity(count);
    for (index, curve) in curves.iter().enumerate() {
        let translated = translated_curve(curve, displacement)?;
        top_coedges.push(CoedgeRecord {
            id: next_id,
            edge_id: 10 + count as u64 + index as u64,
            forward: true,
            pcurve: curve_to_plane_parameters(&translated, top_origin, x_axis, y_axis).or_refuse(KernelStage::Fragment, "plane_parameters")?,
        });
        next_id += 1;
    }
    faces.push(FaceRecord {
        id: next_id + 1,
        surface: make_plane(top_origin, x_axis, y_axis, width, height).or_refuse(KernelStage::Fragment, "make_plane")?,
        same_sense: true,
        loops: vec![LoopRecord {
            id: next_id,
            coedges: top_coedges,
        }],
        name: None,
    });
    next_id += 2;

    let solid = BrepSolid {
        mass_properties_cache: Default::default(),
        cells: Default::default(),
        id: next_id + 1,
        vertices,
        edges,
        shells: vec![ShellRecord { id: next_id, faces }],
        genus: 0,
        kind: crate::BodyKind::Solid,
    };
    profile.lap("topology_surface_pcurves");
    let issues = solid.validate();
    profile.lap("validation");
    if issues.is_empty() {
        Ok(solid)
    } else {
        Err(KernelRefusal::internal(
            KernelStage::Validate,
            "validate",
            format!("Rust extrusion builder produced invalid topology: {issues:?}"),
        ))
    }
}
