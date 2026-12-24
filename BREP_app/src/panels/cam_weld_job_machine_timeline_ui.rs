use super::{finding_reason, rotary_move_label, CamDocument, Report};
use brep_cam::model::{Link, LinkShape};
use brep_cam::weld::machine::{
    Finding, FindingKind, FixedMotionRow, MachineLinkObstacle, PositionerMotionPose,
    PositionerMotionRow, Role, Status, WeldMachine,
};
use brep_cam::{MachineKind, Point3, RigidTransform};
use brep_render::camera::Aabb;
use eframe::egui;
use serde_json::{json, Value};
use std::collections::HashMap;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
enum Filter {
    #[default]
    All,
    Verified,
    Unverified,
    Blocked,
}

impl Filter {
    const OPTIONS: [Self; 4] = [Self::All, Self::Verified, Self::Unverified, Self::Blocked];

    fn label(self) -> &'static str {
        match self {
            Self::All => "All",
            Self::Verified => "Verified",
            Self::Unverified => "Unverified",
            Self::Blocked => "Blocked",
        }
    }

    fn includes(self, status: &Status) -> bool {
        match self {
            Self::All => true,
            Self::Verified => *status == Status::Checked,
            Self::Unverified => *status == Status::Unverified,
            Self::Blocked => *status == Status::Blocked,
        }
    }
}

struct Selection {
    phase: usize,
    row: usize,
    sample: usize,
}

#[derive(Default)]
pub(super) struct Pane {
    selection: Option<Selection>,
    filter: Filter,
}

pub(super) struct Preview {
    pub overlay: Value,
    pub locate: Option<Aabb>,
}

impl Pane {
    pub(super) fn clear(&mut self) {
        self.selection = None;
    }

    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        doc: &CamDocument,
        report: &Report,
        phase_index: usize,
        can_locate: bool,
        prefix: &str,
        hits: &mut HashMap<String, egui::Rect>,
    ) -> Option<Preview> {
        let phase = report.phases.get(phase_index)?;
        let row_at = |index| match &phase.positioner {
            Some(positioner) => positioner.motion_timeline.get(index).map(Row::from),
            None => phase.motion_timeline.get(index).map(Row::from),
        };
        let row_count = phase.positioner.as_ref().map_or(phase.motion_timeline.len(), |positioner| {
            positioner.motion_timeline.len()
        });
        if row_count == 0 {
            return None;
        }
        ui.push_id((prefix, phase_index, "motion-timeline"), |ui| {
            let section = ui.collapsing("Motion timeline", |ui| {
                let previous = self.filter;
                let filter = egui::ComboBox::from_id_salt("rows")
                    .selected_text(self.filter.label())
                    .show_ui(ui, |ui| {
                        for option in Filter::OPTIONS {
                            let response = ui.selectable_value(&mut self.filter, option, option.label());
                            hits.insert(
                                format!("{prefix}:timeline:{phase_index}:filter:{}", option.label().to_ascii_lowercase()),
                                response.rect,
                            );
                        }
                    });
                hits.insert(format!("{prefix}:timeline:{phase_index}:filter"), filter.response.rect);
                if self.filter != previous {
                    self.clear();
                }
                let mut locate = false;
                egui::ScrollArea::vertical().max_height(210.0).show(ui, |ui| {
                    for (row_index, row) in (0..row_count).filter_map(|i| Some((i, row_at(i)?))) {
                        if !self.filter.includes(&row.status) {
                            continue;
                        }
                        let selected = self.selection.as_ref().is_some_and(|pick| {
                            pick.phase == phase_index && pick.row == row_index
                        });
                        let finding = row.finding_index.and_then(|i| phase.findings.get(i));
                        let response = ui.add_enabled_ui(can_locate && row.pose_count() > 0, |ui| {
                            ui.selectable_label(selected, row_label(&row, finding))
                        }).inner;
                        hits.insert(format!("{prefix}:timeline:{phase_index}:row:{row_index}"), response.rect);
                        if response.clicked() {
                            self.selection = Some(Selection { phase: phase_index, row: row_index, sample: 0 });
                            locate = true;
                        }
                    }
                });
                let selection = self.selection.as_mut().filter(|pick| pick.phase == phase_index)?;
                let row = row_at(selection.row)?;
                let count = row.pose_count();
                if count > 1 {
                    let response = ui.add(egui::Slider::new(&mut selection.sample, 0..=count - 1).text("Pose"));
                    hits.insert(format!("{prefix}:timeline:{phase_index}:pose"), response.rect);
                    locate |= response.changed();
                }
                if row.sample_limit_reached {
                    let message = match row.poses {
                        Poses::Fixed(_) => "Some intermediate poses exceeded the capture limit.",
                        Poses::Rotary(_) => "Showing the first checked pose. The remaining poses exceeded the capture limit.",
                    };
                    ui.label(message);
                }
                let pose = row.pose(selection.sample, phase.index_deg)?;
                let time = row.start_seconds.zip(row.seconds)
                    .map_or_else(|| "Elapsed time unavailable".into(), |(start, seconds)| {
                        format!("{:.2} s", start + seconds * pose.fraction)
                    });
                let position = match (phase.positioner.as_ref(), pose.index_deg) {
                    (Some(positioner), Some(index)) => format!("{time} · {} {index:+.2}°", positioner.axis),
                    (None, Some(index)) => format!("{time} · Held index {index:+.2}°"),
                    _ => time,
                };
                ui.label(position);
                if pose.witness {
                    ui.label("Finding pose");
                }
                ui.label(phase.axis_limits.iter().zip(pose.axes).map(|(axis, value)| {
                    let unit = if phase.rotary_axes.contains(&axis.name) { "°" } else { " mm" };
                    format!("{} {value:.2}{unit}", axis.name)
                }).collect::<Vec<_>>().join(" · "));
                let finding = row.finding_index.and_then(|i| phase.findings.get(i))
                    .filter(|_| pose.witness || phase.positioner.is_some());
                preview(doc, report, &phase.setup, pose, finding, locate)
            });
            hits.insert(format!("{prefix}:timeline:{phase_index}"), section.header_response.rect);
            section.body_returned.flatten()
        }).inner
    }
}

struct Row<'a> {
    label: &'a str,
    role: Role,
    from_weld: Option<&'a str>,
    angle: Option<[f64; 2]>,
    process_on: bool,
    start_seconds: Option<f64>,
    seconds: Option<f64>,
    status: Status,
    finding_index: Option<usize>,
    reason: Option<&'a str>,
    sample_limit_reached: bool,
    poses: Poses<'a>,
}

enum Poses<'a> {
    Fixed(&'a FixedMotionRow),
    Rotary(&'a [PositionerMotionPose]),
}

struct Pose<'a> {
    fraction: f64,
    index_deg: Option<f64>,
    axes: &'a [f64],
    tcp_in_base: RigidTransform,
    witness: bool,
}

impl<'a> From<&'a FixedMotionRow> for Row<'a> {
    fn from(row: &'a FixedMotionRow) -> Self {
        Self {
            label: &row.source.weld,
            role: row.source.role,
            from_weld: row.source.from_weld.as_deref(),
            angle: None,
            process_on: row.process_on,
            start_seconds: row.start_seconds,
            seconds: row.seconds,
            status: row.status,
            finding_index: row.finding_index,
            reason: row.reason.as_deref(),
            sample_limit_reached: row.sample_limit_reached,
            poses: Poses::Fixed(row),
        }
    }
}

impl<'a> From<&'a PositionerMotionRow> for Row<'a> {
    fn from(row: &'a PositionerMotionRow) -> Self {
        Self {
            label: &row.pass,
            role: row.role,
            from_weld: row.from_weld.as_deref(),
            angle: Some([row.start_deg, row.end_deg]),
            process_on: row.role == Role::Deposit,
            start_seconds: row.start_seconds,
            seconds: row.seconds,
            status: row.status,
            finding_index: row.finding_index,
            reason: row.reason.as_deref(),
            sample_limit_reached: row.sample_limit_reached,
            poses: Poses::Rotary(&row.poses),
        }
    }
}

impl<'a> Row<'a> {
    fn pose_count(&self) -> usize {
        match self.poses {
            Poses::Fixed(row) => row.poses.len() + usize::from(row.finding_pose.is_some()),
            Poses::Rotary(poses) => poses.len(),
        }
    }

    fn pose(&self, sample: usize, held: Option<f64>) -> Option<Pose<'a>> {
        match self.poses {
            Poses::Fixed(row) => {
                let poses = row.finding_pose.iter().chain(&row.poses);
                let pose = poses.into_iter().nth(sample)?;
                Some(Pose {
                    fraction: pose.fraction,
                    index_deg: held,
                    axes: &pose.axes,
                    tcp_in_base: pose.tcp_in_base,
                    witness: sample == 0 && row.finding_pose.is_some(),
                })
            }
            Poses::Rotary(poses) => {
                let pose = poses.get(sample)?;
                Some(Pose {
                    fraction: pose.fraction,
                    index_deg: Some(pose.index_deg),
                    axes: &pose.axes,
                    tcp_in_base: pose.tcp_in_base,
                    witness: false,
                })
            }
        }
    }
}

fn row_label(row: &Row<'_>, finding: Option<&Finding>) -> String {
    let move_name = rotary_move_label(row.role, row.from_weld);
    let time = row.start_seconds.zip(row.seconds).map_or_else(
        || "Elapsed time unavailable".into(),
        |(start, seconds)| format!("{start:.2}–{:.2} s", start + seconds),
    );
    let state = match row.status {
        Status::Checked => "Verified",
        Status::Unverified => "Unverified",
        Status::Blocked => "Blocked",
    };
    let detail = finding.map(finding_reason).or_else(|| row.reason.map(str::to_owned));
    let process = if row.process_on {
        "Process on"
    } else {
        "Process off"
    };
    let angle = match row.angle {
        Some([start, end]) if start == end => format!(" · Held {start:+.2}°"),
        Some([start, end]) => format!(" · {start:+.2}° to {end:+.2}°"),
        None => String::new(),
    };
    let mut label = format!("{move_name} · {} · {time}{angle} · {process}\n{state}", row.label);
    if let Some(detail) = detail {
        let prefix = format!("{} · ", row.label);
        label.push_str(" · ");
        label.push_str(detail.strip_prefix(&prefix).unwrap_or(&detail));
    }
    if row.pose_count() == 0 {
        label.push_str(" · Machine pose unavailable");
    }
    label
}

fn contact_in_base(machine: &WeldMachine, index_deg: Option<f64>, finding: &Finding) -> Option<Point3> {
    let (point, carried) = match finding.detail {
        FindingKind::Collision { point_in_base, .. }
        | FindingKind::RotatingStockCollision { point_in_base, .. } => (point_in_base, false),
        FindingKind::FixtureClearanceBreach {
            point_at_obstacle_zero_in_base,
            obstacle_carried,
            ..
        } => (point_at_obstacle_zero_in_base?, obstacle_carried),
        FindingKind::MachineLinkClearanceBreach {
            point_at_display_index_in_base,
            obstacle_kind,
            ..
        } => (
            point_at_display_index_in_base?,
            matches!(
                obstacle_kind,
                MachineLinkObstacle::Stock | MachineLinkObstacle::CarriedFixture
            ),
        ),
        _ => return None,
    };
    if carried {
        Some(
            machine
                .indexed_part(index_deg)
                .ok()?
                .apply_point(point),
        )
    } else {
        Some(point)
    }
}

fn preview(
    doc: &CamDocument,
    report: &Report,
    setup: &str,
    pose: Pose<'_>,
    finding: Option<&Finding>,
    locate: bool,
) -> Option<Preview> {
    let binding = report
        .binding
        .setups
        .iter()
        .find(|binding| binding.setup == setup)?;
    let machine = doc.machine(&binding.machine)?;
    let MachineKind::Welding { model } = &machine.kind else {
        return None;
    };
    let frame = model.forward(pose.axes).ok()?;
    let fixed_fixture_contact = finding.is_some_and(|finding| {
        let FindingKind::Collision { obstacle, .. } = &finding.detail else {
            return false;
        };
        doc.setup(setup).is_some_and(|setup| {
            setup.protected.iter().any(|target| target.solid.as_str() == obstacle)
        })
    });
    let model_in_base = if fixed_fixture_contact {
        binding.model_in_base
    } else {
        binding.indexed_model_in_base.unwrap_or(binding.model_in_base)
    };
    let in_model = model_in_base.inverse();
    let tcp = pose.tcp_in_base.then(&in_model);
    let contact = finding
        .and_then(|finding| contact_in_base(model, pose.index_deg, finding))
        .map(|point| in_model.apply_point(point));
    let mut lines = Lines::default();
    let mut previous = in_model.translation;
    for link in &frame.links {
        let point = in_model.apply_point(link.translation);
        lines.line(previous, point, [0.3, 0.65, 0.9]);
        previous = point;
    }
    lines.line(previous, tcp.translation, [0.3, 0.65, 0.9]);
    for solid in &machine.collision.solids {
        let placement = match solid.link {
            Link::Base => RigidTransform::identity(),
            Link::Joint { index } => *frame.links.get(index)?,
            Link::Tool => pose.tcp_in_base,
            Link::Part => continue,
        };
        lines.shape(&solid.shape, placement.then(&in_model));
    }
    for (axis, color) in [
        (Point3::X, [0.95, 0.3, 0.3]),
        (Point3::Y, [0.3, 0.85, 0.45]),
        (Point3::Z, [0.25, 0.6, 1.0]),
    ] {
        lines.line(tcp.translation, tcp.apply_point(axis.scale(8.)), color);
    }
    if let Some(point) = contact {
        let orange = [1.0, 0.45, 0.1];
        for axis in [Point3::X, Point3::Y, Point3::Z] {
            lines.line(point.sub(axis), point.add(axis), orange);
        }
        lines.line(tcp.translation, point, orange);
    }
    let locate = locate.then(|| match contact {
        Some(point) => {
            let mut bounds = Aabb::empty();
            let margin = Point3::new(8., 8., 8.);
            for p in [tcp.translation, point] {
                bounds.expand(coords(p.sub(margin)));
                bounds.expand(coords(p.add(margin)));
            }
            bounds
        }
        None => lines.bounds,
    });
    Some(Preview {
        locate,
        overlay: json!({"name":"cam-weld","renderOrder":6,"lines":{"positions":lines.positions,"colors":lines.colors}}),
    })
}

fn coords(p: Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

struct Lines {
    positions: Vec<f64>,
    colors: Vec<f64>,
    bounds: Aabb,
}

impl Default for Lines {
    fn default() -> Self {
        Self {
            positions: Vec::new(),
            colors: Vec::new(),
            bounds: Aabb::empty(),
        }
    }
}

impl Lines {
    fn line(&mut self, a: Point3, b: Point3, color: [f64; 3]) {
        for p in [a, b] {
            self.bounds.expand(coords(p));
            self.positions.extend(coords(p));
            self.colors.extend(color);
        }
    }

    fn shape(&mut self, shape: &LinkShape, transform: RigidTransform) {
        let mut edge = |a, b| {
            self.line(
                transform.apply_point(a),
                transform.apply_point(b),
                [0.36, 0.6, 0.78],
            )
        };
        match *shape {
            LinkShape::Box { min, max } => {
                let corners = std::array::from_fn::<_, 8, _>(|i| {
                    Point3::new(
                        if i & 1 == 0 { min.x } else { max.x },
                        if i & 2 == 0 { min.y } else { max.y },
                        if i & 4 == 0 { min.z } else { max.z },
                    )
                });
                for (i, &corner) in corners.iter().enumerate() {
                    for bit in [1, 2, 4] {
                        if i & bit == 0 {
                            edge(corner, corners[i | bit]);
                        }
                    }
                }
            }
            LinkShape::Cylinder {
                base,
                axis,
                radius,
                height,
            } => {
                let Some(z) = axis.normalized() else {
                    return;
                };
                let transverse = if z.dot(Point3::X).abs() < 0.9 {
                    Point3::X
                } else {
                    Point3::Y
                };
                let Some(x) = z.cross(transverse).normalized() else {
                    return;
                };
                let y = z.cross(x);
                let offset = z.scale(height);
                let point = |i| {
                    let angle = std::f64::consts::TAU * i as f64 / 16.;
                    base.add(x.scale(radius * angle.cos()))
                        .add(y.scale(radius * angle.sin()))
                };
                for i in 0..16 {
                    let a = point(i);
                    let b = point(i + 1);
                    edge(a, b);
                    edge(a.add(offset), b.add(offset));
                    if i % 4 == 0 {
                        edge(a, a.add(offset));
                    }
                }
            }
        }
    }
}
