//! Setup-bound review of the two electrode contacts for each solved spot station.
use super::weld_job::JobStatus;
use super::{CamDocument, cam_document, edit_cam_document, weld};
use crate::panels::{procedures::Plan, weld_inspections::fingerprint};
use brep_cam::model::{Point3, RigidTransform};
use brep_render::engine_state::{EngineState, csv_field};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::BTreeMap;

const VERSION: u32 = 1;
const NOTICE: &str = "Offline contact targets only. Electrode approach, gun clearance, moves between stations, weld schedules and controller output are outside this review's scope.";

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Settings {
    pub name: String,
    pub setup: String,
    pub weld: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Contact {
    body: String,
    face: String,
    position_mm: [f64; 3],
    thickness_mm: f64,
    edge_mm: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Contacts {
    upper: Contact,
    lower: Contact,
    inward: [f64; 3],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Evidence {
    stage: String,
    feature_revision: Option<String>,
    frame: Option<RigidTransform>,
    procedure: Option<String>,
    process: Option<String>,
    procedure_status: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Saved {
    version: u32,
    settings: Settings,
    evidence: Evidence,
    stations: Vec<SavedStation>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct SavedStation {
    station: String,
    contacts: Contacts,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct Row {
    station: String,
    observed: Option<Contacts>,
    expected: Option<Contacts>,
    findings: Vec<String>,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Review {
    version: u32,
    job: Option<String>,
    settings: Settings,
    status: JobStatus,
    coordinate_space: &'static str,
    notice: &'static str,
    observed: Evidence,
    expected: Option<Evidence>,
    stations: Vec<Row>,
    issues: Vec<String>,
    preview_fingerprint: Option<String>,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct StackLayer {
    body: String,
    entry_face: String,
    exit_face: String,
    entry_mm: f64,
    exit_mm: f64,
    thickness_mm: f64,
    edge_mm: f64,
    interface: String,
    in_stack: bool,
}

#[derive(Deserialize)]
struct StackStation {
    station: String,
    point: [f64; 3],
    inward: [f64; 3],
    layers: Vec<StackLayer>,
    warnings: Vec<String>,
    status: String,
}

impl StackStation {
    fn resolve(self, frame: Option<&RigidTransform>) -> Row {
        let Self {
            station,
            point,
            inward,
            layers,
            warnings: mut findings,
            status,
        } = self;
        if layers.len() > 2 {
            findings.push(format!(
                "Expected two sheets; found {}",
                layers
                    .iter()
                    .map(|layer| layer.body.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        if frame.is_none() {
            findings.push("Resolve the setup frame to place these contacts".into());
        }
        let upper_contact = |layer: &StackLayer, frame: &RigidTransform| Contact {
            body: layer.body.clone(),
            face: layer.entry_face.clone(),
            position_mm: frame
                .apply_point(Point3::from(point).add(Point3::from(inward).scale(layer.entry_mm)))
                .into(),
            thickness_mm: layer.thickness_mm,
            edge_mm: layer.edge_mm,
        };
        let observed = match (frame, layers.as_slice()) {
            (Some(frame), [upper, lower])
                if status == "ATTACHED"
                    && findings.is_empty()
                    && upper.in_stack
                    && lower.in_stack
                    && upper.interface == "CONTACT"
                    && lower.interface == "END"
                    && upper.body != lower.body
                    && !upper.entry_face.is_empty()
                    && !lower.exit_face.is_empty() =>
            {
                Some(Contacts {
                    upper: upper_contact(upper, frame),
                    lower: Contact {
                        body: lower.body.clone(),
                        face: lower.exit_face.clone(),
                        position_mm: frame
                            .apply_point(
                                Point3::from(point).add(Point3::from(inward).scale(lower.exit_mm)),
                            )
                            .into(),
                        thickness_mm: lower.thickness_mm,
                        edge_mm: lower.edge_mm,
                    },
                    inward: frame.apply_vector(inward.into()).into(),
                })
            }
            _ => None,
        };
        if observed.is_none() && findings.is_empty() {
            findings.push(
                "Two distinct contacting sheets with verified outer faces are required".into(),
            );
        }
        Row {
            station,
            observed,
            expected: None,
            findings,
        }
    }
}

pub fn jobs(doc: &CamDocument) -> Vec<super::MultiJobChoice> {
    doc.spot_weld_jobs
        .iter()
        .map(|(id, entry)| super::MultiJobChoice {
            id: id.clone(),
            name: entry["settings"]["name"].as_str().unwrap_or(id).to_owned(),
        })
        .collect()
}

fn load(doc: &CamDocument, job: Option<&str>) -> Result<Option<Saved>, String> {
    job.map(|id| {
        let raw = doc
            .spot_weld_jobs
            .get(id)
            .ok_or_else(|| format!("No spot station job {id}"))?;
        if raw["version"].as_u64() != Some(VERSION.into()) {
            return Err(format!("{id} has an unsupported spot station job version"));
        }
        serde_json::from_value(raw.clone())
            .map_err(|err| format!("Invalid spot station job {id}: {err}"))
    })
    .transpose()
}

fn review(
    state: &EngineState,
    doc: &CamDocument,
    job: Option<&str>,
    settings: Option<Settings>,
) -> Result<(Review, Option<Saved>), String> {
    let saved = load(doc, job)?;
    let use_saved = settings.is_none();
    let settings = settings
        .or_else(|| saved.as_ref().map(|record| record.settings.clone()))
        .ok_or("Supply spot station job settings or a saved job ID")?;
    let mut issues = Vec::new();
    if settings.name.trim().is_empty() || settings.name.chars().any(char::is_control) {
        issues.push("Name the spot station job".into());
    }

    let stage = serde_json::to_value(state.weldment_state().view)
        .ok()
        .and_then(|value| value.as_str().map(str::to_owned))
        .unwrap_or_default();
    let frame = match weld::resolved_frame(state, doc, &settings.setup) {
        Ok(frame) => Some(frame),
        Err(why) => {
            issues.push(format!("Setup {}: {why}", settings.setup));
            None
        }
    };
    let plan = Plan::load_for_job(state)?;
    let procedure = plan.assignments.get(&settings.weld).cloned();
    let record = procedure.as_ref().and_then(|key| plan.records.get(key));
    let process = record.and_then(|record| record.process.clone());
    let procedure_status = record.and_then(|record| record.status.clone());
    match (procedure.as_deref(), procedure_status.as_deref()) {
        (None, _) => issues.push(format!(
            "{}: assign an approved procedure revision",
            settings.weld
        )),
        (Some(_), Some("APPROVED")) => {}
        (Some(key), status) => issues.push(format!(
            "{}: procedure {key} is {}, expected APPROVED",
            settings.weld,
            status.unwrap_or("missing or unclassified")
        )),
    }
    if let Some(process) = process
        .as_deref()
        .map(str::trim)
        .filter(|process| !process.is_empty())
    {
        if !matches!(
            process.to_ascii_lowercase().as_str(),
            "rsw" | "resistance spot" | "resistance spot welding"
        ) {
            issues.push(format!(
                "{}: procedure process {process} does not name resistance spot welding",
                settings.weld
            ));
        }
    }

    let feature = state
        .history
        .features()
        .iter()
        .find(|row| {
            row["type"] == "WELD.SPOT" && row["inputParams"]["id"] == settings.weld.as_str()
        })
        .map(|row| fingerprint(row["inputParams"].clone()));
    let mut stations = match state.active_spot_stations(&settings.weld) {
        Ok(stations) => stations
            .into_iter()
            .map(|value| {
                serde_json::from_value::<StackStation>(value)
                    .map(|station| station.resolve(frame.as_ref()))
                    .map_err(|error| error.to_string())
            })
            .collect::<Result<Vec<_>, _>>()?,
        Err(why) => {
            issues.push(format!("{}: {why}", settings.weld));
            Vec::new()
        }
    };
    let observed = Evidence {
        stage,
        feature_revision: feature,
        frame,
        procedure,
        process,
        procedure_status,
    };
    let available = issues.is_empty()
        && !stations.is_empty()
        && stations.iter().all(|row| row.observed.is_some());
    let candidate = available.then(|| Saved {
        version: VERSION,
        settings: settings.clone(),
        evidence: observed.clone(),
        stations: stations
            .iter()
            .filter_map(|row| {
                row.observed.clone().map(|contacts| SavedStation {
                    station: row.station.clone(),
                    contacts,
                })
            })
            .collect(),
    });
    let status = if use_saved {
        let previous = saved.as_ref().expect("saved job settings");
        if candidate.as_ref() == Some(previous) {
            JobStatus::Current
        } else {
            JobStatus::Stale
        }
    } else if available {
        JobStatus::Draft
    } else {
        JobStatus::Blocked
    };

    if let Some(previous) = &saved {
        let mut expected: BTreeMap<_, _> = previous
            .stations
            .iter()
            .map(|row| (row.station.as_str(), &row.contacts))
            .collect();
        for station in &mut stations {
            station.expected = expected.remove(station.station.as_str()).cloned();
            if status == JobStatus::Stale && station.observed != station.expected {
                station.findings.push(if station.expected.is_some() {
                    "Observed electrode contacts changed".into()
                } else {
                    "New station in the current pattern".into()
                });
            }
        }
        if status == JobStatus::Stale {
            stations.extend(
                previous
                    .stations
                    .iter()
                    .filter(|row| expected.contains_key(row.station.as_str()))
                    .map(|row| Row {
                        station: row.station.clone(),
                        observed: None,
                        expected: Some(row.contacts.clone()),
                        findings: vec!["Station no longer resolves in the current pattern".into()],
                    }),
            );
            for (changed, reason) in [
                (
                    previous.evidence.stage != observed.stage,
                    "Fabrication stage changed",
                ),
                (
                    previous.evidence.feature_revision != observed.feature_revision,
                    "Authored spot pattern changed",
                ),
                (
                    previous.evidence.frame != observed.frame,
                    "Resolved setup frame changed",
                ),
                (
                    previous.evidence.procedure != observed.procedure
                        || previous.evidence.procedure_status != observed.procedure_status,
                    "Assigned procedure revision changed",
                ),
            ] {
                if changed {
                    issues.push(reason.into());
                }
            }
        }
    }
    let preview_fingerprint = candidate
        .as_ref()
        .map(|candidate| fingerprint(json!([job, saved, candidate])));
    Ok((
        Review {
            version: VERSION,
            job: job.map(str::to_owned),
            settings,
            status,
            coordinate_space: "CAM_SETUP",
            notice: NOTICE,
            observed,
            expected: saved.map(|record| record.evidence),
            stations,
            issues,
            preview_fingerprint,
        },
        candidate,
    ))
}

pub fn read(
    state: &EngineState,
    job: Option<&str>,
    settings: Option<Settings>,
) -> Result<Review, String> {
    Ok(review(state, &cam_document(state)?, job, settings)?.0)
}

pub fn save(
    state: &mut EngineState,
    job: Option<&str>,
    settings: Settings,
    preview: &str,
) -> Result<Review, String> {
    if let Some(why) = state.history.locked().or_else(|| state.history.busy()) {
        return Err(why.into());
    }
    let doc = cam_document(state)?;
    let (mut result, candidate) = review(state, &doc, job, Some(settings))?;
    let Some(candidate) = candidate else {
        let reasons = result
            .issues
            .into_iter()
            .chain(result.stations.into_iter().flat_map(|row| {
                row.findings
                    .into_iter()
                    .map(move |reason| format!("{}: {reason}", row.station))
            }))
            .collect::<Vec<_>>();
        return Err(format!(
            "Spot station job is incomplete. {}",
            reasons.join(". ")
        ));
    };
    if result.preview_fingerprint.as_deref() != Some(preview) {
        return Err("Spot station job changed. Review the current preview before saving.".into());
    }
    let value = serde_json::to_value(&candidate).map_err(|error| error.to_string())?;
    let same = match job {
        Some(id) => doc
            .spot_weld_jobs
            .get(id)
            .filter(|old| *old == &value)
            .map(|_| id),
        None => doc
            .spot_weld_jobs
            .iter()
            .find(|(_, old)| *old == &value)
            .map(|(id, _)| id.as_str()),
    };
    let id = if let Some(id) = same {
        id.to_owned()
    } else {
        edit_cam_document(state, None, |doc| {
            let id = job
                .map(str::to_owned)
                .unwrap_or_else(|| doc.next_id("SPOTJOB"));
            doc.spot_weld_jobs.insert(id.clone(), value);
            Ok(id)
        })?
    };
    result.preview_fingerprint = Some(fingerprint(json!([id, candidate, candidate])));
    result.job = Some(id);
    result.status = JobStatus::Current;
    result.expected = Some(result.observed.clone());
    for row in &mut result.stations {
        row.expected = row.observed.clone();
    }
    Ok(result)
}

const CSV_HEADER: &str = "Job,Name,Setup,Weld,Stage,Procedure,Station,Upper body,Upper face,Upper X (mm),Upper Y (mm),Upper Z (mm),Upper thickness (mm),Upper edge (mm),Lower body,Lower face,Lower X (mm),Lower Y (mm),Lower Z (mm),Lower thickness (mm),Lower edge (mm),Inward X,Inward Y,Inward Z,Coverage\r\n";

impl Contact {
    fn csv_fields(&self) -> Vec<String> {
        let mut fields = vec![csv_field(&self.body), csv_field(&self.face)];
        fields.extend(
            self.position_mm
                .into_iter()
                .chain([self.thickness_mm, self.edge_mm])
                .map(|n| n.to_string()),
        );
        fields
    }
}

impl Review {
    fn csv(&self) -> Result<(String, usize), String> {
        if self.status != JobStatus::Current {
            return Err(
                "Spot station CSV requires a current saved job. Review and save it again.".into(),
            );
        }
        let mut text = CSV_HEADER.to_owned();
        let prefix = [
            self.job.as_deref().unwrap_or_default(),
            &self.settings.name,
            &self.settings.setup,
            &self.settings.weld,
            &self.observed.stage,
            self.observed.procedure.as_deref().unwrap_or_default(),
        ]
        .map(csv_field);
        for row in &self.stations {
            let contacts = row
                .observed
                .as_ref()
                .ok_or_else(|| format!("{} has no verified contacts", row.station))?;
            let fields = prefix
                .iter()
                .cloned()
                .chain([csv_field(&row.station)])
                .chain(contacts.upper.csv_fields())
                .chain(contacts.lower.csv_fields())
                .chain(contacts.inward.map(|n| n.to_string()))
                .chain([csv_field(NOTICE)])
                .collect::<Vec<_>>();
            text.push_str(&fields.join(","));
            text.push_str("\r\n");
        }
        Ok((text, self.stations.len()))
    }
}

pub fn export_csv(state: &EngineState, job: &str) -> Result<(String, usize), String> {
    state.body_readable()?;
    read(state, Some(job), None)?.csv()
}

#[path = "cam_spot_job_ui.rs"]
mod ui;
pub(super) use ui::{Panel, spot_welds};
