//! Exact members through an open chain of tangent lines and arcs.
use super::{
    common, finish_body, section_circle, BendFaces, Sides, stock_plan, xyz, MemberBend, MemberBendEndTrim,
    MemberBendProfile, MemberBendSection, MemberBendStations,
};
use crate::feature_pipeline::{FeatureContext, FeatureResult, Frame};
use crate::step::CircularArc;
use crate::{BrepSolid, NurbsCurve, SelfIntersectionOptions, Vec3};
use std::f64::consts::PI;

#[path = "member_bend_end.rs"]
mod end_trim;

pub(super) const JOIN_TOLERANCE: f64 = 1e-7;
pub(super) const DIRECTION_TOLERANCE: f64 = 1e-9;
const INTERIOR_CAP: &str = "interior pipe cap";

pub(super) struct Span {
    pub(super) path: String,
    pub(super) start: Vec3,
    pub(super) end: Vec3,
    pub(super) incoming: Vec3,
    outgoing: Vec3,
    pub(super) length: f64,
    pub(super) arc: Option<CircularArc>,
}

impl Span {
    /// Name the faces this span sweeps, once its ends are marked or trimmed,
    /// and record those of a bend under its path edge.
    pub(super) fn name_faces(&self, piece: &mut BrepSolid, id: &str, sides: &Sides, bends: &mut BendFaces) {
        sides.name(piece, id, Some(&self.path), id);
        if self.arc.is_some() {
            let names = piece.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| face.name.clone());
            bends.insert(self.path.clone(), names.filter(|name| name != INTERIOR_CAP).collect());
        }
    }

    pub(super) fn read(segment: common::PathSegment, section: Option<MemberBendSection>) -> Result<Self, String> {
        let curve = segment.curve;
        let [first, last] = curve.domain()?;
        let start = curve.evaluate(first)?;
        let end = curve.evaluate(last)?;
        let incoming = curve.unit_tangent(first, first, last)?;
        let outgoing = curve.unit_tangent(last, first, last)?;
        let (length, arc) = if curve.degree == 1 && curve.control_points.len() == 2 {
            (end.sub(start).length(), None)
        } else {
            let arc = crate::step::recognize_circular_arc(&curve).ok_or_else(|| {
                format!(
                    "{} must be a straight line or exact circular arc",
                    segment.name
                )
            })?;
            if !(arc.sweep > 0.0 && arc.sweep <= PI + 1e-12) {
                return Err(format!(
                    "{} must turn through at most 180 degrees",
                    segment.name
                ));
            }
            if let Some(MemberBendSection::Round { diameter_mm }) = section {
                if arc.radius <= diameter_mm * 0.5 {
                    return Err(format!(
                        "{} centreline radius must exceed the outside radius",
                        segment.name
                    ));
                }
            }
            (arc.radius * arc.sweep, Some(arc))
        };
        if !length.is_finite() || length <= JOIN_TOLERANCE {
            return Err(format!(
                "{} must have a finite positive length",
                segment.name
            ));
        }
        Ok(Self {
            path: segment.name,
            start,
            end,
            incoming,
            outgoing,
            length,
            arc,
        })
    }

    fn section_axes(&self, normal: Vec3, section: MemberBendSection) -> Result<[Vec3; 2], String> {
        // The carried normal aligns both rims at joins between bend planes.
        let across = self.incoming.cross(normal).normalized()?;
        if let MemberBendSection::Rectangular { roll_deg, .. } = section {
            let roll = roll_deg.rem_euclid(360.0).to_radians();
            return Ok([
                across.rotate_about(self.incoming, roll),
                normal.rotate_about(self.incoming, roll),
            ]);
        }
        Ok([across, normal])
    }

    fn annulus(
        &self,
        [width, height]: [Vec3; 2],
        section: MemberBendSection,
        wall: f64,
    ) -> Result<BrepSolid, String> {
        let (outer, inner) = match section {
            MemberBendSection::Round { diameter_mm } => (
                section_circle(self.start, width, height, diameter_mm * 0.5)?,
                section_circle(self.start, width, height, diameter_mm * 0.5 - wall)?,
            ),
            MemberBendSection::Rectangular {
                width_mm,
                height_mm,
                ..
            } => {
                if let Some(arc) = &self.arc {
                    // Each corner keeps its radial distance as the section
                    // turns. Check the most inward corner in this bend's frame.
                    let radial = self.incoming.cross(arc.axis).normalized()?;
                    let inward_reach = 0.5
                        * (width_mm * width.dot(radial).abs()
                            + height_mm * height.dot(radial).abs());
                    if arc.radius <= inward_reach {
                        return Err(format!(
                            "{} centreline radius must exceed the section's inward reach",
                            self.path
                        ));
                    }
                }
                let rectangle = |inset: f64| -> Result<Vec<_>, String> {
                    let half_width = width.scale(width_mm * 0.5 - inset);
                    let half_height = height.scale(height_mm * 0.5 - inset);
                    let corners = [
                        self.start.sub(half_width).sub(half_height),
                        self.start.add(half_width).sub(half_height),
                        self.start.add(half_width).add(half_height),
                        self.start.sub(half_width).add(half_height),
                    ];
                    (0..4)
                        .map(|i| crate::make_line(corners[i], corners[(i + 1) % 4]))
                        .collect()
                };
                (rectangle(0.0)?, rectangle(wall)?)
            }
        };
        self.form(&outer, &[inner])
    }

    pub(super) fn form(&self, outer: &[NurbsCurve], holes: &[Vec<NurbsCurve>]) -> Result<BrepSolid, String> {
        match &self.arc {
            Some(arc) => {
                crate::revolve_profile_with_holes(outer, holes, arc.center, arc.axis, arc.sweep)
            }
            None => crate::extrude_profile_with_holes(outer, holes, self.incoming, self.length),
        }
        .map_err(|error| error.to_string())
    }

    pub(super) fn mark_caps(
        &self,
        solid: &mut BrepSolid,
        section: Option<MemberBendSection>,
        drop_start: bool,
        drop_end: bool,
    ) -> Result<(), String> {
        let mut counts = [0, 0];
        for face in solid.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
            if !face.surface.is_affine()? {
                continue;
            }
            let edge = face
                .loops
                .first()
                .and_then(|boundary| boundary.coedges.first())
                .and_then(|coedge| solid.edges.iter().find(|edge| edge.id == coedge.edge_id))
                .ok_or(if section.is_some() { "missing pipe cap rim" } else { "missing company section cap rim" })?;
            // The two caps of a 180° bend share a plane. Use a point on
            // the actual rim to identify which station the cap belongs to.
            let point = edge.curve.evaluate(edge.t0)?;
            let (start, end) = match section {
                Some(MemberBendSection::Round { diameter_mm }) => {
                    let outside = diameter_mm * 0.5;
                    (
                        point.sub(self.start).length() <= outside + JOIN_TOLERANCE,
                        point.sub(self.end).length() <= outside + JOIN_TOLERANCE,
                    )
                }
                _ => {
                    // Polygonal stock also has planar sidewalls. Only
                    // count a plane through an end station normal to travel.
                    let [u, _] = face.surface.domain_u()?;
                    let [v, _] = face.surface.domain_v()?;
                    let cap_normal = face.surface.normal(u, v)?;
                    let at_station = |station: Vec3, tangent: Vec3| {
                        cap_normal.cross(tangent).length() <= DIRECTION_TOLERANCE
                            && point.sub(station).dot(tangent).abs() <= JOIN_TOLERANCE
                    };
                    match (
                        at_station(self.start, self.incoming),
                        at_station(self.end, self.outgoing),
                    ) {
                        (false, false) => continue,
                        (true, true) => {
                            let nearer_start =
                                point.sub(self.start).length() < point.sub(self.end).length();
                            (nearer_start, !nearer_start)
                        }
                        ends => ends,
                    }
                }
            };
            let (index, drop) = match (start, end) {
                (true, false) => (0, drop_start),
                (false, true) => (1, drop_end),
                _ => return Err(format!("could not identify the end caps of {}", self.path)),
            };
            counts[index] += 1;
            if drop {
                face.name = Some(INTERIOR_CAP.into());
            }
        }
        if counts != [1, 1] {
            let caps = if section.is_some() { "annular end caps" } else { "end caps" };
            return Err(format!("{} must form two {caps}", self.path));
        }
        Ok(())
    }

    fn trim_end(
        &self,
        piece: &mut BrepSolid,
        [width, height]: [Vec3; 2],
        section: MemberBendSection,
        plane: Frame,
        at_start: bool,
    ) -> Result<f64, String> {
        let end = if at_start { "start" } else { "end" };
        let normal = plane.z_axis.normalized()?;
        let along = normal.dot(self.incoming);
        if along.abs() <= DIRECTION_TOLERANCE {
            return Err(format!("{end} trim plane is parallel to the end span"));
        }
        let station = plane.origin.sub(self.start).dot(normal) / along;
        // Plane intersection station is affine in the section coordinates.
        // The support of the outer section gives its exact station extremes.
        let x = width.dot(normal);
        let y = height.dot(normal);
        let reach = match section {
            MemberBendSection::Round { diameter_mm } => diameter_mm * 0.5 * x.hypot(y),
            MemberBendSection::Rectangular {
                width_mm,
                height_mm,
                ..
            } => 0.5 * (width_mm * x.abs() + height_mm * y.abs()),
        } / along.abs();
        if !(station - reach > JOIN_TOLERANCE && station + reach < self.length - JOIN_TOLERANCE) {
            return Err(format!(
                "the whole {end} trim must lie inside the straight {end} span"
            ));
        }

        // Keep the cap parameter frame facing along the extrusion, so the
        // old cap's sense and outer/inner boundary winding are still correct.
        let cut = Frame::from_origin_normal(
            self.start.add(self.incoming.scale(station)),
            normal.scale(along.signum()),
        )?;
        self.trim_rim(piece, cut, at_start)
            .map_err(|error| format!("{end} trim failed: {error}"))?;
        Ok(if at_start {
            station
        } else {
            self.length - station
        })
    }

    pub(super) fn trim_rim(&self, piece: &mut BrepSolid, cut: Frame, at_start: bool) -> Result<(), String> {
        end_trim::trim_extrusion_end(piece, cut, self.incoming.scale(self.length), at_start)
    }
}

pub(super) fn validate_chain<'a>(spans: &'a [Span], no_bend: &str) -> Result<(Vec3, Option<&'a str>), String> {
    let normal = spans
        .iter()
        .find_map(|span| span.arc.as_ref().map(|arc| arc.axis))
        .ok_or(no_bend)?;
    let origin = spans[0].start;
    let off_plane = spans.iter().find(|span| {
        [span.start, span.end]
            .iter()
            .any(|p| p.sub(origin).dot(normal).abs() > JOIN_TOLERANCE)
            || span
                .arc
                .as_ref()
                .is_some_and(|arc| arc.axis.cross(normal).length() > DIRECTION_TOLERANCE)
    }).map(|span| span.path.as_str());
    for pair in spans.windows(2) {
        if pair[0].end.sub(pair[1].start).length() > JOIN_TOLERANCE {
            return Err(format!("{} and {} do not meet", pair[0].path, pair[1].path));
        }
        if pair[0].outgoing.sub(pair[1].incoming).length() > DIRECTION_TOLERANCE {
            return Err(format!(
                "{} and {} must meet tangentially",
                pair[0].path, pair[1].path
            ));
        }
    }
    let stations = std::iter::once(origin)
        .chain(spans.iter().map(|span| span.end))
        .collect::<Vec<_>>();
    if stations.iter().enumerate().any(|(i, point)| {
        stations[..i]
            .iter()
            .any(|previous| point.sub(*previous).length() <= JOIN_TOLERANCE)
    }) {
        return Err("choose an open centreline without repeated stations".into());
    }
    Ok((normal, off_plane))
}

pub(super) fn sew_spans(pieces: &[BrepSolid], open_message: &str) -> Result<BrepSolid, String> {
    let stitched = super::super::tube::stitch_faces(pieces, &|_, face| {
        face.name.as_deref() == Some(INTERIOR_CAP)
    });
    let (body, report) =
        crate::sew_solid(&stitched, JOIN_TOLERANCE).map_err(|error| error.to_string())?;
    if report.open_edges_after != 0 || !report.oriented_outward {
        return Err(open_message.into());
    }
    Ok(body)
}

pub(super) fn has_span_clearance(body: &BrepSolid) -> Result<bool, String> {
    let scan = crate::solid_self_intersections(body, SelfIntersectionOptions::for_solid(body))?;
    Ok(!(scan.truncated || scan.is_flagged() || scan.undecided > 0 || scan.fold_undecided > 0))
}

pub(super) fn build(
    ctx: &FeatureContext,
    path: Vec<common::PathSegment>,
    section: MemberBendSection,
    wall: f64,
    orientation: Option<Vec3>,
    end_planes: [Option<Frame>; 2],
    allowance: Option<f64>,
) -> Result<FeatureResult, String> {
    let area = match section {
        MemberBendSection::Round { diameter_mm } => PI * wall * (diameter_mm - wall),
        MemberBendSection::Rectangular {
            width_mm,
            height_mm,
            ..
        } => 2.0 * wall * (width_mm + height_mm - 2.0 * wall),
    };
    let spans = path
        .into_iter()
        .map(|segment| Span::read(segment, Some(section)))
        .collect::<Result<Vec<_>, _>>()?;
    let (mut normal, off_plane) = validate_chain(&spans, "a bent pipe needs at least one circular bend")?;
    for (plane, span, end) in [
        (end_planes[0], &spans[0], "start"),
        (end_planes[1], &spans[spans.len() - 1], "end"),
    ] {
        if plane.is_some() && span.arc.is_some() {
            return Err(format!("{end} trim needs a straight {end} span"));
        }
    }
    if let Some(direction) = orientation {
        let direction = direction.normalized()?;
        if direction.cross(spans[0].incoming).length() <= DIRECTION_TOLERANCE {
            return Err("orientation datum must have a direction across the entry tangent".into());
        }
        normal = direction;
    }
    let transport = off_plane.is_some() || orientation.is_some();
    let mut trim_offsets = [0.0; 2];
    let sides = match section {
        MemberBendSection::Round { .. } => Sides::round(true),
        MemberBendSection::Rectangular { .. } => Sides::hollow_rectangle(),
    };
    let mut bends = BendFaces::new();
    let mut pieces = spans
        .iter()
        .enumerate()
        .map(|(index, span)| {
            if transport {
                // A join can be tangent within tolerance without the two
                // unit vectors being bit-identical. Correct that drift before
                // drawing the section in the next span's normal plane.
                let along = normal.dot(span.incoming);
                normal = normal.sub(span.incoming.scale(along)).normalized()?;
            }
            let axes = span.section_axes(normal, section)?;
            let mut piece = span.annulus(axes, section, wall)?;
            let first = index == 0;
            let last = index + 1 == spans.len();
            let trim = if first && end_planes[0].is_some() {
                end_planes[0].map(|plane| (plane, true))
            } else if last {
                end_planes[1].map(|plane| (plane, false))
            } else {
                None
            };
            if let Some((plane, at_start)) = trim {
                let end = if at_start { 0 } else { 1 };
                trim_offsets[end] = span.trim_end(&mut piece, axes, section, plane, at_start)?;
            } else {
                span.mark_caps(&mut piece, Some(section), !first, !last)?;
            }
            span.name_faces(&mut piece, &ctx.id, &sides, &mut bends);
            if transport {
                if let Some(arc) = &span.arc {
                    normal = normal.rotate_about(arc.axis, arc.sweep);
                }
            }
            Ok(piece)
        })
        .collect::<Result<Vec<_>, String>>()?;
    let body = if spans.len() == 1 {
        pieces.pop().ok_or("could not build the hollow bend")?
    } else {
        sew_spans(&pieces, "could not join both pipe rims into one closed shell")?
    };
    if body.shells.len() != 1 || body.genus != 1 || !body.validate().is_empty() {
        return Err("could not join both pipe rims into one closed shell".into());
    }
    if !has_span_clearance(&body)? {
        return Err(
            "the pipe crosses itself or the span clearance could not be established".into(),
        );
    }
    let length = spans.iter().map(|span| span.length).sum::<f64>();
    let [start_offset_mm, end_offset_mm] = trim_offsets;
    let finished_length_mm = length - (start_offset_mm + end_offset_mm);
    let stock_plan = stock_plan(allowance, length, finished_length_mm)?;
    let mut result = finish_body(ctx, body, area * finished_length_mm, bends)?;
    let end_trim = end_planes
        .iter()
        .any(Option::is_some)
        .then_some(MemberBendEndTrim {
            finished_length_mm,
            start_offset_mm,
            end_offset_mm,
        });
    let mut station = 0.0;
    let multiple_spans = spans.len() > 1;
    for span in spans {
        let start_station = station;
        station += span.length;
        if let Some(arc) = span.arc {
            let row = MemberBend {
                id: ctx.id.clone(),
                path: span.path,
                profile: MemberBendProfile::Hollow { section, wall_mm: wall },
                radius_mm: arc.radius,
                angle_deg: arc.sweep.to_degrees(),
                centerline_length_mm: span.length,
                volume_mm3: area * span.length,
                start_mm: xyz(span.start),
                end_mm: xyz(span.end),
                center_mm: xyz(arc.center),
                axis: xyz(arc.axis),
                stations: multiple_spans.then(|| MemberBendStations {
                    bend_number: result.member_bend_rows.len() + 1,
                    start_mm: start_station,
                    end_mm: station,
                    total_length_mm: length,
                }),
                end_trim,
                stock_plan,
                company_frame: None,
            };
            if multiple_spans {
                result.member_bend_rows.push(row);
            } else {
                result.member_bend = Some(row);
            }
        }
    }
    Ok(result)
}
