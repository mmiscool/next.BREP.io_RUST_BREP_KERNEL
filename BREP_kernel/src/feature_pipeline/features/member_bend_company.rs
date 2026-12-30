use super::{chain, common, finish_body_checked, name_bend, BendFaces, Sides, named_trim_plane, section_circle, shop_allowance, stock_plan, xyz, CompanyBendFrame, CompanyBendSection, CompanyFrameRule, MemberBend, MemberBendEndTrim, MemberBendProfile, MemberBendStations, NamedTrimPlane};
use crate::feature_pipeline::frame_section::{Resolved, Shape, Stock};
use crate::feature_pipeline::{FeatureContext, FeatureResult, Frame};
use crate::step::CircularArc;
use crate::{NurbsCurve, Vec3};
use serde_json::Value;
use std::f64::consts::PI;

const TRIM_ENDS: [(&str, &str); 2] = [("startTrimPlane", "start"), ("endTrimPlane", "end")];

struct CompanyTrim {
    cut: Frame,
    offset: f64,
    centroid_offset: f64,
}

struct CompanyStock {
    resolved: Resolved,
    datum: [f64; 2],
    roll: f64,
    label: String,
    section: CompanyBendSection,
    hole_count: usize,
}

impl CompanyStock {
    fn read(ctx: &FeatureContext) -> Result<Self, String> {
        let section = Stock::section_from_params(ctx.params)?;
        let label = format!("company section '{}' revision '{}'", section.code, section.revision);
        let resolved = section.resolve().map_err(|error| format!("{label}: {error}"))?;
        let hole_count = match &resolved.shape {
            Shape::Round { bore, .. } => usize::from(*bore > 0.0),
            Shape::Box { wall, .. } => usize::from(wall.is_some()),
            Shape::Polygon { holes, .. } => holes.len(),
        };
        let insertion = ctx.param("insertion").and_then(Value::as_str).unwrap_or("Center");
        let datum = resolved.datum(insertion).map_err(|error| format!("{label}: {error}"))?;
        let roll_deg = common::optional_number(ctx, "roll")
            .map_err(|error| format!("{label}: {error}"))?.unwrap_or(0.0);
        if !roll_deg.is_finite() {
            return Err(format!("{label}: section roll must be finite"));
        }
        Ok(Self {
            resolved, datum, roll: roll_deg.rem_euclid(360.0).to_radians(), label, hole_count,
            section: CompanyBendSection {
                code: section.code, revision: section.revision, insertion: insertion.into(), roll_deg,
            },
        })
    }

    fn rolled_axes(&self, x: Vec3, y: Vec3, tangent: Vec3) -> [Vec3; 2] {
        [x.rotate_about(tangent, self.roll), y.rotate_about(tangent, self.roll)]
    }

    fn centre_at(&self, datum_point: Vec3, [x, y]: [Vec3; 2]) -> Vec3 {
        datum_point.sub(x.scale(self.datum[0])).sub(y.scale(self.datum[1]))
    }

    fn contours(&self, datum_point: Vec3, [x, y]: [Vec3; 2]) -> Result<(Vec<NurbsCurve>, Vec<Vec<NurbsCurve>>), String> {
        let centre = self.centre_at(datum_point, [x, y]);
        if let Shape::Round { diameter, bore } = &self.resolved.shape {
            // Start the same four exact arcs in the carried frame on every span.
            // A circle built from just the normal could choose different rim breaks.
            let circle = |diameter| section_circle(centre, x, y, diameter * 0.5);
            let holes = (*bore > 0.0).then(|| circle(*bore)).transpose()?.into_iter().collect();
            return Ok((circle(*diameter)?, holes));
        }
        self.resolved.contours(centre, x, y)
    }

    fn bend_volume(&self, arc: &CircularArc, [x, y]: [Vec3; 2], path: &str) -> Result<f64, String> {
        if let Shape::Round { diameter, .. } = &self.resolved.shape {
            if arc.radius - diameter * 0.5 <= chain::JOIN_TOLERANCE {
                return Err(format!("{} on '{path}': centreline radius must exceed the outside radius", self.label));
            }
        }
        let [u, v] = [x.dot(arc.x_axis), y.dot(arc.x_axis)];
        let centre_radius = arc.radius - (u * self.datum[0] + v * self.datum[1]);
        // The exact outer support also bounds every inner corner. A positive
        // radius keeps all of the revolved section on one side of the axis.
        if centre_radius - self.resolved.support([-u, -v]) <= chain::JOIN_TOLERANCE {
            return Err(format!("{}: the section reaches the bend axis on '{path}'", self.label));
        }
        // The material centroid follows a concentric arc. Its radius determines volume.
        let centroid_radius = centre_radius + u * self.resolved.centroid[0] + v * self.resolved.centroid[1];
        Ok(self.resolved.area * centroid_radius * arc.sweep)
    }

    fn prepare_trim(
        &self,
        span: &chain::Span,
        [u, v]: [Vec3; 2],
        plane: &NamedTrimPlane,
        at_start: bool,
    ) -> Result<CompanyTrim, String> {
        let end = if at_start { "start" } else { "end" };
        let error = |reason| format!("{end} trim reference '{}' on '{}': {reason}", plane.name, span.path);
        let normal = plane.frame.z_axis.normalized()
            .map_err(|_| error("the plane normal must be nonzero"))?;
        let along = normal.dot(span.incoming);
        if along.abs() <= chain::DIRECTION_TOLERANCE {
            return Err(error("the plane is parallel to the terminal span"));
        }
        let station = plane.frame.origin.sub(span.start).dot(normal) / along;
        let gradient = [-u.dot(normal) / along, -v.dot(normal) / along];
        let station_at = |[x, y]: [f64; 2]| {
            station + gradient[0] * (x - self.datum[0]) + gradient[1] * (y - self.datum[1])
        };
        // The section's support in both directions bounds every rim generator,
        // even when the insertion datum sits away from the material.
        let centre_station = station_at([0.0; 2]);
        let min = centre_station - self.resolved.support([-gradient[0], -gradient[1]]);
        let max = centre_station + self.resolved.support(gradient);
        let inward = |from_start| if at_start { from_start } else { span.length - from_start };
        let (near, far) = if at_start { (min, max) } else { (inward(max), inward(min)) };
        let tolerance = chain::JOIN_TOLERANCE;
        let interior_limit = span.length - tolerance;
        if !near.is_finite() || !far.is_finite() {
            return Err(error("the intersection with the section must have finite stations"));
        }
        if far <= tolerance {
            return Err(error("the plane misses the straight terminal span"));
        }
        if near >= interior_limit {
            return Err(error("the plane would leave no material on the terminal span"));
        }
        if far >= interior_limit {
            return Err(error("the cut would reach the bend or adjoining span"));
        }
        if near <= tolerance || !(station > tolerance && station < interior_limit) {
            return Err(error("the whole cut and its centreline intersection must lie inside the straight terminal span"));
        }

        let cut = Frame::from_origin_normal(
            span.start.add(span.incoming.scale(station)),
            normal.scale(along.signum()),
        ).map_err(|reason| format!("{end} trim reference '{}': {reason}", plane.name))?;
        Ok(CompanyTrim {
            cut,
            offset: inward(station),
            // The average removed length is the plane's station at the material
            // centroid. The insertion datum controls the schedule instead.
            centroid_offset: inward(station_at(self.resolved.centroid)),
        })
    }
}

pub(super) fn build(
    ctx: &FeatureContext,
    path_name: &str,
    path: Vec<common::PathSegment>,
) -> Result<FeatureResult, String> {
    let path_error = |why| format!("company centreline '{path_name}': {why}");
    let [segment] = path.as_slice() else {
        return build_chain(ctx, path_name, path);
    };
    let curve = &segment.curve;
    let arc = crate::step::recognize_circular_arc(curve)
        .ok_or_else(|| path_error("pick one exact circular arc"))?;
    if !(arc.sweep > 0.0 && arc.sweep <= PI + 1e-12) {
        return Err(path_error("use an open arc through at most 180 degrees"));
    }

    let stock = CompanyStock::read(ctx)?;
    let label = &stock.label;
    for (key, end) in TRIM_ENDS {
        if let Some(name) = common::first_reference_name(ctx.param(key)) {
            return Err(format!("{label}: {end} trim reference '{name}' needs a straight terminal span"));
        }
    }
    let [x, y] = stock.rolled_axes(arc.x_axis, arc.axis, arc.y_axis);
    let volume_mm3 = stock.bend_volume(&arc, [x, y], path_name)?;
    let length = arc.radius * arc.sweep;
    let stock_plan = stock_plan(shop_allowance(ctx)?, length, length)?;
    let [t0, t1] = curve.domain()?;
    let start = curve.evaluate(t0)?;
    let end = curve.evaluate(t1)?;
    let (outer, holes) = stock.contours(start, [x, y])
        .map_err(|error| format!("{label}: {error}"))?;
    let mut body = crate::revolve_profile_with_holes(&outer, &holes, arc.center, arc.axis, arc.sweep)
        .map_err(|error| format!("{label} on '{path_name}': {error}"))?;
    let invalid = format!("{label} on '{path_name}': the bend must form one valid shell with the expected volume and through holes");
    if body.genus != holes.len() as i64 {
        return Err(invalid);
    }
    let bends = name_bend(&mut body, &ctx.id, &Sides::of_section(&stock.resolved.shape, true), path_name);
    let mut result = finish_body_checked(ctx, body, volume_mm3, &invalid, bends)?;
    result.member_bend = Some(MemberBend {
        id: ctx.id.clone(),
        path: path_name.into(),
        profile: MemberBendProfile::Company { company_section: stock.section },
        radius_mm: arc.radius,
        angle_deg: arc.sweep.to_degrees(),
        centerline_length_mm: length,
        volume_mm3,
        start_mm: xyz(start),
        end_mm: xyz(end),
        center_mm: xyz(arc.center),
        axis: xyz(arc.axis),
        stations: None,
        end_trim: None,
        stock_plan,
        company_frame: None,
    });
    Ok(result)
}

fn build_chain(
    ctx: &FeatureContext,
    path_name: &str,
    path: Vec<common::PathSegment>,
) -> Result<FeatureResult, String> {
    let path_error = |error| format!("company centreline '{path_name}': {error}");
    let spans = path.into_iter().map(|segment| chain::Span::read(segment, None))
        .collect::<Result<Vec<_>, _>>().map_err(path_error)?;
    let (normal, off_plane) = chain::validate_chain(&spans, "include at least one circular arc")
        .map_err(path_error)?;
    let stock = CompanyStock::read(ctx)?;
    let [start_plane, end_plane] = TRIM_ENDS.map(|(key, end)| named_trim_plane(ctx, key, end));
    let end_planes = [start_plane?, end_plane?];
    for (index, end, span) in [(0, "start", &spans[0]), (1, "end", &spans[spans.len() - 1])] {
        if let Some(plane) = &end_planes[index] {
            if span.arc.is_some() {
                return Err(format!("{end} trim reference '{}' needs a straight terminal span; '{}' is a bend", plane.name, span.path));
            }
        }
    }
    let spatial_frames = off_plane.is_some().then(|| carried_frames(&spans, normal, &stock)).transpose()?;
    let label = &stock.label;
    let length = spans.iter().map(|span| span.length).sum::<f64>();
    let allowance = shop_allowance(ctx)?;
    let mut station = 0.0;
    let mut expected = 0.0;
    let mut trim_offsets = [0.0; 2];
    let mut rows = Vec::new();
    let mut pieces = Vec::with_capacity(spans.len());
    let sides = Sides::of_section(&stock.resolved.shape, true);
    let mut bends = BendFaces::new();
    for (index, span) in spans.iter().enumerate() {
        let span_error = |error| format!("{label} on '{}': {error}", span.path);
        let ([x, y], company_frame) = if let Some(frames) = &spatial_frames {
            frames[index]
        } else {
            // The fixed plane normal keeps the clocking across a change in bend direction.
            let across = span.incoming.cross(normal).normalized().map_err(span_error)?;
            (stock.rolled_axes(across, normal, span.incoming), None)
        };
        let first = index == 0;
        let last = index + 1 == spans.len();
        let trim = if first {
            end_planes[0].as_ref()
        } else if last {
            end_planes[1].as_ref()
        } else {
            None
        };
        let cut = trim.map(|plane| stock.prepare_trim(span, [x, y], plane, first)).transpose()?;
        let start_station = station;
        station += span.length;
        let volume = if let Some(arc) = &span.arc {
            let volume_mm3 = stock.bend_volume(arc, [x, y], &span.path)?;
            rows.push(MemberBend {
                id: ctx.id.clone(),
                path: span.path.clone(),
                profile: MemberBendProfile::Company { company_section: stock.section.clone() },
                radius_mm: arc.radius,
                angle_deg: arc.sweep.to_degrees(),
                centerline_length_mm: span.length,
                volume_mm3,
                start_mm: xyz(span.start),
                end_mm: xyz(span.end),
                center_mm: xyz(arc.center),
                axis: xyz(arc.axis),
                stations: Some(MemberBendStations {
                    bend_number: rows.len() + 1,
                    start_mm: start_station,
                    end_mm: station,
                    total_length_mm: length,
                }),
                end_trim: None,
                stock_plan: None,
                company_frame,
            });
            volume_mm3
        } else {
            stock.resolved.area * cut.as_ref().map_or(span.length, |cut| span.length - cut.centroid_offset)
        };
        expected += volume;
        let (outer, holes) = stock.contours(span.start, [x, y]).map_err(span_error)?;
        let mut piece = span.form(&outer, &holes).map_err(span_error)?;
        if let (Some(plane), Some(cut)) = (trim, cut) {
            span.trim_rim(&mut piece, cut.cut, first)
                .map_err(|error| format!("trim reference '{}' on '{}': {error}", plane.name, span.path))?;
            trim_offsets[usize::from(!first)] = cut.offset;
        } else {
            span.mark_caps(&mut piece, None, !first, !last).map_err(span_error)?;
        }
        span.name_faces(&mut piece, &ctx.id, &sides, &mut bends);
        pieces.push(piece);
    }
    let chain_error = |error| format!("{label} on '{path_name}': {error}");
    let body = chain::sew_spans(&pieces, "could not join the company section rims into one closed shell")
        .map_err(chain_error)?;
    let invalid = format!("{label} on '{path_name}': the bend must form one valid shell with the expected volume and through holes");
    if body.genus != stock.hole_count as i64 || body.shells.len() != 1 || !body.validate().is_empty() {
        return Err(invalid);
    }
    if !chain::has_span_clearance(&body).map_err(chain_error)? {
        return Err(chain_error("the section crosses itself or the span clearance could not be established".into()));
    }
    let [start_offset_mm, end_offset_mm] = trim_offsets;
    let finished_length_mm = length - (start_offset_mm + end_offset_mm);
    let stock_plan = stock_plan(allowance, length, finished_length_mm)?;
    let end_trim = end_planes.iter().any(Option::is_some).then_some(MemberBendEndTrim {
        finished_length_mm, start_offset_mm, end_offset_mm,
    });
    for row in &mut rows {
        row.end_trim = end_trim;
        row.stock_plan = stock_plan;
    }
    let mut result = finish_body_checked(ctx, body, expected, &invalid, bends)?;
    result.member_bend_rows = rows;
    Ok(result)
}

struct OutgoingRim<'a> {
    path: &'a str,
    point: Vec3,
    tangent: Vec3,
    axes: [Vec3; 2],
}

impl OutgoingRim<'_> {
    fn align_to(&self, span: &chain::Span, stock: &CompanyStock) -> Result<[Vec3; 2], String> {
        let invalid = || format!(
            "{}: the section frame cannot stay continuous at the join between '{}' and '{}'",
            stock.label, self.path, span.path
        );
        let turn = self.tangent.cross(span.incoming);
        let sin = turn.length();
        let cos = self.tangent.dot(span.incoming);
        if cos <= 0.0 {
            return Err(invalid());
        }
        let axes = if sin > 0.0 {
            let axis = turn.scale(1.0 / sin);
            self.axes.map(|vector| vector.rotate_about(axis, sin.atan2(cos)))
        } else {
            self.axes
        };
        let before = stock.centre_at(self.point, self.axes);
        let after = stock.centre_at(span.start, axes);
        // The placement difference is affine. A check of the corner points
        // also bounds the mismatch over the enclosed rim and any void.
        let point_matches = |[u, v]: [f64; 2]| {
            let old = before.add(self.axes[0].scale(u)).add(self.axes[1].scale(v));
            let new = after.add(axes[0].scale(u)).add(axes[1].scale(v));
            old.sub(new).length() <= chain::JOIN_TOLERANCE
        };
        let rim_matches = match &stock.resolved.shape {
            Shape::Polygon { outer, .. } => outer.iter().copied().all(point_matches),
            Shape::Round { diameter, .. } => {
                // The column norms bound the frame shift over the whole disk.
                let du = axes[0].sub(self.axes[0]).length();
                let dv = axes[1].sub(self.axes[1]).length();
                before.sub(after).length() + diameter * 0.5 * du.hypot(dv) <= chain::JOIN_TOLERANCE
            }
            Shape::Box { width, height, .. } => {
                let [u, v] = [width * 0.5, height * 0.5];
                [[-u, -v], [u, -v], [u, v], [-u, v]].into_iter().all(point_matches)
            }
        };
        if !rim_matches {
            return Err(invalid());
        }
        Ok(axes)
    }
}

fn carried_frames(
    spans: &[chain::Span], first_bend_axis: Vec3, stock: &CompanyStock,
) -> Result<Vec<([Vec3; 2], Option<CompanyBendFrame>)>, String> {
    let entry = &spans[0];
    let entry_error = |error| format!("{} on '{}': {error}", stock.label, entry.path);
    let u = entry.incoming.cross(first_bend_axis).normalized().map_err(entry_error)?;
    let v = u.cross(entry.incoming).normalized().map_err(entry_error)?;
    let mut axes = stock.rolled_axes(u, v, entry.incoming);
    let mut incoming: Option<OutgoingRim<'_>> = None;
    let mut previous_axis = first_bend_axis;
    let mut frames = Vec::with_capacity(spans.len());
    for span in spans {
        if let Some(rim) = &incoming {
            axes = rim.align_to(span, stock)?;
        }
        let frame = span.arc.as_ref().map(|arc| {
            let plane_change_deg = previous_axis.cross(arc.axis).length()
                .atan2(previous_axis.dot(arc.axis).abs()).to_degrees();
            previous_axis = arc.axis;
            CompanyBendFrame {
                rule: CompanyFrameRule::RotationMinimizing,
                plane_change_deg,
                entry_u: xyz(axes[0]),
                entry_v: xyz(axes[1]),
            }
        });
        frames.push((axes, frame));

        // Advance the same rolled frame with the exact motion that makes the span.
        // There is no spin about travel on a line or additional roll on an arc.
        let (point, tangent, exit_axes) = if let Some(arc) = &span.arc {
            let rotate = |vector: Vec3| vector.rotate_about(arc.axis, arc.sweep);
            (arc.center.add(rotate(span.start.sub(arc.center))), rotate(span.incoming), axes.map(rotate))
        } else {
            (span.start.add(span.incoming.scale(span.length)), span.incoming, axes)
        };
        incoming = Some(OutgoingRim { path: &span.path, point, tangent, axes: exit_axes });
    }
    Ok(frames)
}
