use super::{clear_stale_motion, CamDocument, JobSettings, JointInput, Motion, Point3, RigidTransform, Row, RowStatus};
use brep_cam::weld::sequence::{PipeRotation, CROWN_CLOCK_TOLERANCE_DEG};
use brep_render::engine_state::EngineState;
use eframe::egui;
use std::collections::{BTreeMap, BTreeSet, HashMap};

const AXIS_DIRECTION_TOLERANCE: f64 = 1e-8;
const AXIS_DISTANCE_TOLERANCE_MM: f64 = 1e-6;

pub(super) fn apply_seam_order<'a>(
    rows: &mut [JointInput],
    settings: &JobSettings,
    setup_of: impl Fn(&str) -> Option<&'a str>,
) -> Result<(), String> {
    let mut sections = Vec::new();
    for (setup, order) in &settings.rotary_seam_order {
        let members: BTreeMap<_, _> = rows.iter().enumerate()
            .filter(|(_, row)| settings.rotated_pipes.contains(&row.weld)
                && setup_of(&row.weld) == Some(setup.as_str()))
            .map(|(i, row)| (row.weld.as_str(), i))
            .collect();
        let mut ranks = BTreeMap::new();
        for (i, seam) in order.iter().enumerate() {
            if !members.contains_key(seam.as_str()) {
                return Err(format!("{setup}: {seam} is not assigned as a rotating seam in this setup"));
            }
            if ranks.insert(seam.as_str(), i).is_some() {
                return Err(format!("{setup}: {seam} is repeated in the rotary seam order"));
            }
        }
        if let Some(seam) = members.keys().find(|seam| !ranks.contains_key(*seam)) {
            return Err(format!("{setup}: {seam} is missing from the rotary seam order"));
        }
        if members.len() < 2 {
            return Err(format!("{setup}: a rotary seam order needs at least two rotating seams"));
        }
        let start = members.values().copied().min().expect("at least two seams");
        let end = members.values().copied().max().expect("at least two seams");
        if end - start + 1 != members.len() {
            return Err(format!("{setup}: place the rotating seams together in fabrication order before setting their job order"));
        }
        sections.push((start..=end, ranks));
    }
    for (range, ranks) in sections {
        rows[range].sort_by_key(|row| ranks[row.weld.as_str()]);
    }
    Ok(())
}

pub(super) fn edit_seam_order<'a>(
    ui: &mut egui::Ui,
    doc: &CamDocument,
    settings: &mut JobSettings,
    rows: impl Iterator<Item = (&'a str, &'a str)>,
    prefix: &str,
    hits: &mut HashMap<String, egui::Rect>,
) {
    let mut groups = BTreeMap::<&str, Vec<&str>>::new();
    for (setup, seam) in rows.filter(|(_, seam)| settings.rotated_pipes.contains(*seam)) {
        groups.entry(setup).or_default().push(seam);
    }
    let setups: BTreeSet<_> = groups.iter().filter(|(_, rows)| rows.len() >= 2)
        .map(|(setup, _)| (*setup).to_owned())
        .chain(settings.rotary_seam_order.keys().cloned()).collect();
    if setups.is_empty() {
        return;
    }
    let key = format!("{prefix}:rotary-order");
    let section = ui.collapsing("Rotary seam order", |ui| {
        for setup in setups {
            let name = doc.setup(&setup).map_or(setup.as_str(), |record| record.name.as_str());
            ui.strong(name);
            if settings.rotary_seam_order.contains_key(&setup) {
                let reset = ui.button("Use fabrication order");
                hits.insert(format!("{key}:{setup}:reset"), reset.rect);
                if reset.clicked() {
                    settings.rotary_seam_order.remove(&setup);
                }
            }
            let Some(seams) = groups.get(setup.as_str()).filter(|rows| rows.len() >= 2) else { continue };
            for (i, seam) in seams.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{}. {seam}", i + 1));
                    for (label, action, target) in [
                        ("↑", "earlier", i.checked_sub(1)),
                        ("↓", "later", (i + 1 < seams.len()).then_some(i + 1)),
                    ] {
                        let Some(target) = target else { continue };
                        let button = ui.small_button(label).on_hover_text(format!("Move {seam} {action}"));
                        hits.insert(format!("{key}:{setup}:{seam}:{action}"), button.rect);
                        if button.clicked() {
                            let mut order: Vec<_> = seams.iter().map(|seam| (*seam).to_owned()).collect();
                            order.swap(i, target);
                            settings.rotary_seam_order.insert(setup.clone(), order);
                        }
                    }
                });
            }
        }
    });
    hits.insert(key, section.header_response.rect);
}

pub(super) struct SharedSetup {
    pub stock: BTreeSet<String>,
}

pub(super) fn model_index(rotation: PipeRotation, to_model: &RigidTransform) -> Option<RigidTransform> {
    let centre = to_model.apply_point(rotation.centre);
    let axis = to_model.apply_vector(rotation.axis);
    let angle = rotation.index_deg.rem_euclid(360.).to_radians();
    let mut transform = RigidTransform::axis_angle(axis, angle, Point3::ZERO).ok()?;
    transform.translation = centre.sub(transform.apply_vector(centre));
    transform.validate().ok()?;
    Some(transform)
}

pub(super) fn rotation(row: &Row) -> Option<PipeRotation> {
    row.workpiece
        .and_then(|workpiece| workpiece.rotation)
        .or_else(|| row.pipe_layers.as_ref()?.passes.first()?.rotation)
}

#[derive(Debug, serde::Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct ReindexRequirement {
    pub from_weld: String,
    /// Short signed move about the preceding seam's solved axis.
    pub clock_change_deg: f64,
}

impl ReindexRequirement {
    pub(super) fn between(from: &Row, to: &Row) -> Option<Self> {
        let angle = rotation(from)?.clock_change_to(rotation(to)?);
        (angle.abs() > CROWN_CLOCK_TOLERANCE_DEG).then(|| Self {
            from_weld: from.weld.clone(),
            clock_change_deg: angle,
        })
    }

    pub(super) fn label(&self) -> String {
        format!("Parked reindex required from {} · {:+.3}° about the seam axis · review in Machine qualification",
            self.from_weld, self.clock_change_deg)
    }
}

pub(super) fn shared_setup(
    state: &EngineState,
    setup: &brep_cam::Setup,
    rows: &[(usize, &Row)],
    settings: &JobSettings,
) -> Result<Option<SharedSetup>, String> {
    let setup_id = &setup.id;
    let rotates = |row: &Row| settings.rotated_pipes.contains(&row.weld);
    let Some((_, first_rotating)) = rows.iter().find(|(_, row)| rotates(row)) else {
        return Ok(None);
    };
    if rows.len() == 1 {
        return Ok(None);
    }
    if let Some((_, fixed)) = rows.iter().find(|(_, row)| !rotates(row)) {
        return Err(format!(
            "{} needs a dedicated rotating setup. {setup_id} also has fixed weld {}",
            first_rotating.weld, fixed.weld,
        ));
    }
    let ring = |row: &Row| {
        state
            .circumferential_groove(&row.weld)
            .zip(rotation(row))
            .ok_or_else(|| {
                format!(
                    "{}: {setup_id} needs a solved rotating pipe and crown clock for this seam",
                    row.weld
                )
            })
    };
    let (first_pipe, first) = ring(first_rotating)?;
    let mut stock = BTreeSet::from(first_pipe.solids.clone());
    let mut previous_supports = &first_pipe.solids;
    for pair in rows.windows(2) {
        let [(previous_index, previous), (index, row)] = pair else {
            unreachable!("pairs have two rows")
        };
        if *index != previous_index + 1 {
            return Err(format!(
                "{} and {} must be consecutive in rotating setup {setup_id}",
                previous.weld, row.weld
            ));
        }
        let (pipe, turn) = ring(row)?;
        if first.axis.cross(turn.axis).length() > AXIS_DIRECTION_TOLERANCE
            || turn.centre.sub(first.centre).cross(first.axis).length() > AXIS_DISTANCE_TOLERANCE_MM
        {
            return Err(format!(
                "{} and {} are not coaxial in {setup_id}",
                first_rotating.weld, row.weld
            ));
        }
        if !pipe
            .solids
            .iter()
            .any(|solid| previous_supports.contains(solid))
        {
            return Err(format!(
                "{} and {} do not share a solved pipe body in {setup_id}",
                previous.weld, row.weld
            ));
        }
        stock.extend(pipe.solids.iter().cloned());
        previous_supports = &pipe.solids;
    }
    if let brep_cam::Stock::FromSolid { solid } = &setup.stock {
        if rows.iter().any(|(_, row)| &row.weld == solid) {
            return Err(format!(
                "{solid}: select the rotating stock body instead of the modeled bead"
            ));
        }
        stock.insert(solid.clone());
    }
    if let Some(reason) = setup.positioner_fixture_conflicts().into_iter().next() {
        return Err(format!("{setup_id}: {reason}"));
    }
    for fixture in setup.protected.iter().chain(&setup.positioner_fixtures) {
        let name = fixture.solid.as_str();
        if stock.contains(name) || rows.iter().any(|(_, row)| row.weld == name) {
            return Err(format!("{setup_id}: {name} has both a fixture role and a weld stock or deposited-metal role"));
        }
    }
    Ok(Some(SharedSetup { stock }))
}

pub(super) fn refuse(row: &mut Row, motion: &mut Option<Motion>, reason: &str, pinned: bool) {
    if row.status == RowStatus::Ready {
        row.reason = Some(reason.into());
        clear_stale_motion(row);
        if !pinned {
            row.status = RowStatus::Refused;
        }
        *motion = None;
    }
}
