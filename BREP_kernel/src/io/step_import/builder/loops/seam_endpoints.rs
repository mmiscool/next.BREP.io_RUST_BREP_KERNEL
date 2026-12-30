//! A doubled seam can meet a written vertex just inside one periodic chart
//! limit. Restore the fitted trace only when both joins have compatible lifts.

use super::*;

pub(super) struct Pin {
    pub(super) index: usize,
    pub(super) axis: usize,
    pub(super) boundary: f64,
    pub(super) fitted: NurbsCurve,
}

struct Use<'a> {
    pin: &'a Pin,
    placed: &'a Placed,
    joins: [Vec3; 2],
}

struct Tolerances {
    vertex: f64,
    join: f64,
    fit: f64,
}

fn in_order<T>([start, end]: [T; 2], forward: bool) -> [T; 2] {
    if forward {
        [start, end]
    } else {
        [end, start]
    }
}

fn uv(point: (f64, f64)) -> Vec3 {
    Vec3::new(point.0, point.1, 0.0)
}

fn axis_value(point: Vec3, axis: usize) -> f64 {
    if axis == 0 {
        point.x
    } else {
        point.y
    }
}

fn shift_on_axis(curve: &NurbsCurve, axis: usize, shift: f64) -> Option<NurbsCurve> {
    let (du, dv) = if axis == 0 {
        (shift, 0.0)
    } else {
        (0.0, shift)
    };
    shift_pcurve(curve, du, dv).ok()
}

fn their_vertices(edge: &EdgeRecord, forward: bool) -> [u64; 2] {
    in_order([edge.start_vertex_id, edge.end_vertex_id], forward)
}

fn read_endpoints(curve: &NurbsCurve) -> Option<[Vec3; 2]> {
    let [start, end] = curve.domain().ok()?;
    Some([curve.evaluate(start).ok()?, curve.evaluate(end).ok()?])
}

fn distance_to_vertex(surface: &NurbsSurface, point: Vec3, vertex: Vec3) -> Option<f64> {
    let surface_point = surface.evaluate_extended(point.x, point.y).ok()?;
    let distance = surface_point.sub(vertex).length();
    distance.is_finite().then_some(distance)
}

fn canonical_end_knots(knots: &[f64], degree: usize, controls: usize, [lo, hi]: [f64; 2]) -> bool {
    lo.is_finite()
        && hi.is_finite()
        && knots.windows(2).all(|pair| pair[0] <= pair[1])
        && knots[..=degree].iter().all(|&k| k == lo)
        && knots[degree + 1] > lo
        && knots.iter().rev().take(degree + 1).all(|&k| k == hi)
        && knots[controls - 1] < hi
}

impl<'a> Use<'a> {
    fn at(builder: &SolidBuilder<'_>, placed: &'a [Placed], pin: &'a Pin) -> Option<Self> {
        let item = &placed[pin.index];
        let previous = &placed[(pin.index + placed.len() - 1) % placed.len()];
        let next = &placed[(pin.index + 1) % placed.len()];
        let before = builder.edge_record(previous.edge_id);
        let after = builder.edge_record(next.edge_id);
        let edge = builder.edge_record(item.edge_id);
        if previous.edge_id == item.edge_id
            || next.edge_id == item.edge_id
            || before.degenerate
            || after.degenerate
            || their_vertices(edge, item.forward)
                != [
                    their_vertices(before, previous.forward)[1],
                    their_vertices(after, next.forward)[0],
                ]
        {
            return None;
        }
        Some(Self {
            pin,
            placed: item,
            joins: [uv(previous.end), uv(next.start)],
        })
    }

    fn ends(&self) -> [Vec3; 2] {
        [uv(self.placed.start), uv(self.placed.end)]
    }

    fn misses(&self, surface: &NurbsSurface, vertices: [Vec3; 2], band: f64) -> Option<[bool; 2]> {
        let [start, end] = in_order(self.ends(), self.placed.forward);
        Some([
            distance_to_vertex(surface, start, vertices[0])? > band,
            distance_to_vertex(surface, end, vertices[1])? > band,
        ])
    }

    fn closes_at(
        &self,
        surface: &NurbsSurface,
        ends: [Vec3; 2],
        vertices: [Vec3; 2],
        misses: [bool; 2],
        tolerance: &Tolerances,
    ) -> Option<()> {
        let vertices = in_order(vertices, self.placed.forward);
        let misses = in_order(misses, self.placed.forward);
        for (i, end) in ends.into_iter().enumerate() {
            if !finite_point(end)
                || !finite_point(self.joins[i])
                || end.sub(self.joins[i]).length() > tolerance.join
                || (!misses[i] && end.sub(self.ends()[i]).length() > tolerance.join)
                || distance_to_vertex(surface, end, vertices[i])? > tolerance.vertex
                || distance_to_vertex(surface, self.joins[i], vertices[i])? > tolerance.vertex
            {
                return None;
            }
        }
        Some(())
    }
}

/// Use one fitted native trace, reversed and translated by one period for the
/// other coedge. Choosing or moving the two endpoints independently could
/// close the UV loops on different 3D curves.
fn try_native_lift(
    surface: &NurbsSurface,
    edge: &EdgeRecord,
    vertices: [Vec3; 2],
    [base, mate]: [&Use<'_>; 2],
    [lo, hi]: [f64; 2],
    misses: [bool; 2],
    tolerance: &Tolerances,
) -> Option<[NurbsCurve; 2]> {
    let axis = base.pin.axis;
    let period = hi - lo;
    let fitted = &base.pin.fitted;
    let [t0, t1] = fitted.domain().ok()?;
    let degree = fitted.degree;
    // Moving an end control interpolates the desired UV only on its active
    // clamped end span. In particular, reject unused over-clamped controls.
    if !canonical_end_knots(&fitted.knots, degree, fitted.control_points.len(), [t0, t1]) {
        return None;
    }

    let miss_in_trim_order = in_order(misses, base.placed.forward);
    let old = base.ends();
    let desired: [Vec3; 2] = std::array::from_fn(|i| {
        if miss_in_trim_order[i] {
            base.joins[i]
        } else {
            old[i]
        }
    });
    for (point, miss) in desired.into_iter().zip(miss_in_trim_order) {
        let coordinate = axis_value(point, axis);
        if miss && !(lo < coordinate && coordinate < hi) {
            return None;
        }
    }
    let middle = fitted.evaluate(t0 + (t1 - t0) * 0.5).ok()?;
    let turns = ((base.pin.boundary - axis_value(middle, axis)) / period).round();
    if !turns.is_finite() || turns.abs() > 1.0 {
        return None;
    }
    let aligned = shift_on_axis(fitted, axis, turns * period)?;
    let native = snap_curve_endpoints(&aligned, desired[0], desired[1], 0.0).ok()?;
    // These controls keep the trace in a single seam neighborhood. A
    // control can cross the chart limit because both stored rails agree
    // over their whole length.
    if !native.control_points.iter().all(|control| {
        control.w.is_finite()
            && control.w > 0.0
            && control.point().ok().is_some_and(|point| {
                let coordinate = axis_value(point, axis);
                finite_point(point)
                    && (coordinate - base.pin.boundary).abs() <= SEAM_BOUNDARY_FRACTION * period
            })
    }) {
        return None;
    }

    let other = shift_on_axis(
        &native.reversed().ok()?,
        axis,
        mate.pin.boundary - base.pin.boundary,
    )?;
    for (use_, curve) in [(base, &native), (mate, &other)] {
        use_.closes_at(surface, read_endpoints(curve)?, vertices, misses, tolerance)?;
        if !pcurve_tracks_edge_with(
            curve,
            &edge.curve,
            [edge.t0, edge.t1],
            use_.placed.forward,
            |u, v| surface.evaluate_extended(u, v),
            |distance| distance.is_finite() && distance <= tolerance.fit,
        )
        .ok()?
        {
            return None;
        }
    }
    Some([native, other])
}

fn repair_pair(
    surface: &NurbsSurface,
    edge: &EdgeRecord,
    vertices: [Vec3; 2],
    [first, second]: [&Use<'_>; 2],
    tolerance: &Tolerances,
    unproved_lift: &mut bool,
) -> Option<[NurbsCurve; 2]> {
    let axis = first.pin.axis;
    let [lo, hi] = if axis == 0 {
        surface.domain_u()
    } else {
        surface.domain_v()
    }
    .ok()?;
    if edge.degenerate
        || edge.start_vertex_id == edge.end_vertex_id
        || axis != second.pin.axis
        || first.placed.forward == second.placed.forward
        || !((first.pin.boundary == lo && second.pin.boundary == hi)
            || (first.pin.boundary == hi && second.pin.boundary == lo))
    {
        return None;
    }
    let misses = first.misses(surface, vertices, tolerance.vertex)?;
    if misses == [false, false] || misses != second.misses(surface, vertices, tolerance.vertex)? {
        return None;
    }
    // A sampled closed-direction check can miss a rail mismatch at an
    // interior wrap. Require an exact zero bound between the stored rails.
    if surface.seam_rail_gap(axis == 0) != Some(0.0) {
        *unproved_lift = true;
        return None;
    }
    try_native_lift(
        surface,
        edge,
        vertices,
        [first, second],
        [lo, hi],
        misses,
        tolerance,
    )
    .or_else(|| {
        let [b, a] = try_native_lift(
            surface,
            edge,
            vertices,
            [second, first],
            [lo, hi],
            misses,
            tolerance,
        )?;
        Some([a, b])
    })
}

impl SolidBuilder<'_> {
    pub(super) fn repair_seam_endpoint_pairs(
        &self,
        surface: &NurbsSurface,
        face_ref: usize,
        placed: &mut [Placed],
        pins: &[Pin],
        join: f64,
        fit: f64,
    ) {
        let Ok(scale) = surface_scale(surface) else {
            return;
        };
        let tolerance = Tolerances {
            vertex: self.loop_vertex_identity_band(scale),
            join,
            fit,
        };
        let pinned: HashSet<_> = pins.iter().map(|pin| pin.index).collect();
        let mut by_edge: Vec<_> = pins
            .iter()
            .map(|pin| (placed[pin.index].edge_id, pin))
            .collect();
        by_edge.sort_by_key(|&(edge, pin)| (edge, pin.index));
        let debug = brep_geometry::env_read::var("BREP_DEBUG_STEP_LOOP").is_ok();
        let mut declined_lifts = 0;
        for group in by_edge.chunk_by(|a, b| a.0 == b.0) {
            let [(_, first), (_, second)] = group else {
                continue;
            };
            // Neighbors of the pair must remain fixed while it is repaired.
            if group.iter().any(|(_, pin)| {
                pinned.contains(&((pin.index + placed.len() - 1) % placed.len()))
                    || pinned.contains(&((pin.index + 1) % placed.len()))
            }) {
                continue;
            }
            let (Some(a), Some(b)) = (Use::at(self, placed, first), Use::at(self, placed, second))
            else {
                continue;
            };
            let edge = self.edge_record(a.placed.edge_id);
            let vertices = [
                self.vertex_point(edge.start_vertex_id),
                self.vertex_point(edge.end_vertex_id),
            ];
            let mut unproved_lift = false;
            let Some([a, b]) = repair_pair(
                surface,
                edge,
                vertices,
                [&a, &b],
                &tolerance,
                &mut unproved_lift,
            ) else {
                if unproved_lift {
                    declined_lifts += 1;
                    if debug {
                        eprintln!(
                            "STEP SEAM ENDPOINTS face #{face_ref} edge {}: period lift unproved",
                            edge.id
                        );
                    }
                }
                continue;
            };
            let (Some([a0, a1]), Some([b0, b1])) = (read_endpoints(&a), read_endpoints(&b)) else {
                continue;
            };
            if debug {
                eprintln!(
                    "STEP SEAM ENDPOINTS face #{face_ref} edge {}: ({:.12}, {:.12})->({:.12}, {:.12}), ({:.12}, {:.12})->({:.12}, {:.12})",
                    edge.id, a0.x, a0.y, a1.x, a1.y, b0.x, b0.y, b1.x, b1.y,
                );
            }
            for (pin, pcurve, start, end) in [(first, a, a0, a1), (second, b, b0, b1)] {
                let item = &mut placed[pin.index];
                item.pcurve = pcurve;
                item.start = (start.x, start.y);
                item.end = (end.x, end.y);
            }
        }
        if debug && declined_lifts != 0 {
            eprintln!(
                "STEP SEAM ENDPOINTS face #{face_ref}: {declined_lifts} unproved period lifts"
            );
        }
    }
}

