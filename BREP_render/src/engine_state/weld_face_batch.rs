//! Exact trial review and atomic apply for face/member weld batches.
use super::EngineState;
use brep_kernel::Vec3;
use brep_kernel::feature_pipeline::{
    FaceSeam, FilletRun, HistoryRequest, JointRun, discover_face_seams, weldment,
};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeSet;
use std::hash::{DefaultHasher, Hash, Hasher};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields, rename_all = "camelCase")]
pub struct WeldFacePicks {
    pub faces: Vec<String>,
    pub members: Vec<String>,
    pub leg_size: f64,
    pub leg_size2: Option<f64>,
    pub review_distance_mm: Option<f64>,
}

impl Default for WeldFacePicks {
    fn default() -> Self {
        Self {
            faces: Vec::new(),
            members: Vec::new(),
            leg_size: 2.0,
            leg_size2: None,
            review_distance_mm: None,
        }
    }
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldFaceReview {
    pub preview_key: String,
    pub review_distance_mm: f64,
    pub rows: Vec<WeldFaceRow>,
}

#[derive(Clone, Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldFaceRow {
    pub index: usize,
    pub faces: [String; 2],
    pub members: [String; 2],
    pub edge: Option<String>,
    pub stations: Option<[[f64; 3]; 2]>,
    pub reason: Option<String>,
}

impl From<FaceSeam> for WeldFaceRow {
    fn from(seam: FaceSeam) -> Self {
        Self {
            index: 0,
            faces: seam.faces,
            members: seam.members,
            edge: seam.edge,
            stations: seam.stations,
            reason: seam.reason,
        }
    }
}

impl WeldFaceRow {
    fn picks(&self) -> Option<Vec<String>> {
        self.reason.is_none().then_some(())?;
        Some(vec![
            self.edge.as_ref()?.clone(),
            self.faces[0].clone(),
            self.faces[1].clone(),
        ])
    }
}

fn xyz(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
fn vector(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn fitted_stations(run: &FilletRun) -> Option<[[f64; 3]; 2]> {
    let JointRun::Line { displacement } = run.joint.run else {
        return None;
    };
    let start = run.joint.root;
    Some([xyz(start), xyz(start.add(displacement))])
}

fn same_faces(a: &[String; 2], b: &[String; 2]) -> bool {
    a == b || a[0] == b[1] && a[1] == b[0]
}

fn same_interval(a: [[f64; 3]; 2], b: [[f64; 3]; 2], lateral_tolerance: f64) -> bool {
    let [origin, end] = a.map(vector);
    let direction = end.sub(origin);
    let length = direction.length();
    if length <= 1e-7 {
        return false;
    }
    let direction = direction.scale(1.0 / length);
    let [delta0, delta1] = b.map(|point| vector(point).sub(origin));
    let station0 = delta0.dot(direction);
    let station1 = delta1.dot(direction);
    let tolerance = (length * 1e-9).max(1e-7);
    station0.min(station1).abs() <= tolerance
        && (station0.max(station1) - length).abs() <= tolerance
        && delta0.cross(direction).length() <= lateral_tolerance
        && delta1.cross(direction).length() <= lateral_tolerance
}

impl EngineState {
    pub fn weld_face_preview_key(&self, picks: &WeldFacePicks) -> String {
        let mut digest = DefaultHasher::new();
        self.history_revision().hash(&mut digest);
        self.applied_generation().hash(&mut digest);
        brep_kernel::parts_library_revision().hash(&mut digest);
        self.run_pending().hash(&mut digest);
        self.expression_preview().is_some().hash(&mut digest);
        self.run_request_value().to_string().hash(&mut digest);
        serde_json::to_string(picks)
            .unwrap_or_default()
            .hash(&mut digest);
        format!("{:016x}", digest.finish())
    }

    pub fn review_weld_faces(&self, picks: &WeldFacePicks) -> Result<WeldFaceReview, String> {
        if self.run_pending() || self.expression_preview().is_some() {
            return Err(
                "Finish rebuilding and close the expression preview before reviewing welds".into(),
            );
        }
        if self.history.rollback() != self.history.len().saturating_sub(1)
            || self.weldment_state().view != weldment::View::AsMachined
        {
            return Err(
                "Roll to the end and choose As machined before reviewing a fitted weld batch"
                    .into(),
            );
        }
        if picks.faces.is_empty() && picks.members.is_empty() {
            return Err("Pick joint faces or one or more whole members".into());
        }
        let second = picks.leg_size2.unwrap_or(0.0);
        if !picks.leg_size.is_finite()
            || picks.leg_size <= 0.0
            || !second.is_finite()
            || second < 0.0
        {
            return Err("Use a positive leg and a nonnegative second leg".into());
        }
        let leg = picks.leg_size.max(second);
        let reach = picks.review_distance_mm.unwrap_or(2.0 * leg);
        if !reach.is_finite() || reach < 0.0 {
            return Err("Use a finite nonnegative joint review distance".into());
        }
        let preview_key = self.weld_face_preview_key(picks);
        let request: HistoryRequest =
            serde_json::from_value(self.run_request_value()).map_err(|error| error.to_string())?;
        let existing = self.fitted_fillet_runs();
        let mut used = self.seam_owners();
        let solved = self.execute_plugin_history(&request);
        if let Some(reason) = solved
            .results
            .iter()
            .find_map(|result| result.error.as_ref())
        {
            return Err(format!(
                "Resolve the model before reviewing welds · {reason}"
            ));
        }
        for result in &solved.results {
            if let Some(edge) = result
                .weld_source_seam
                .as_ref()
                .filter(|_| !result.added.is_empty())
            {
                used.entry(edge.clone()).or_insert(result.id.clone());
            }
        }
        let legs = [
            picks.leg_size,
            if second > 0.0 { second } else { picks.leg_size },
        ];
        let candidates = discover_face_seams(
            &solved.results,
            &picks.faces,
            &picks.members,
            reach.max(1e-7),
            legs,
        )?;
        let mut rows: Vec<WeldFaceRow> = Vec::new();
        for candidate in candidates {
            let mut row = WeldFaceRow::from(candidate);
            if let Some(edge) = &row.edge {
                let existing_weld = used.get(edge).map(String::as_str).or_else(|| {
                    let stations = row.stations?;
                    existing
                        .iter()
                        .find(|run| {
                            same_faces(&run.joint.faces, &row.faces)
                                && fitted_stations(run).is_some_and(|other| {
                                    same_interval(stations, other, reach.max(1e-7))
                                })
                        })
                        .map(|run| run.joint.id.as_str())
                });
                if let Some(owner) = existing_weld {
                    row.reason = Some(format!("Already welded by {owner}"));
                }
            }
            if let Some(references) = row.picks() {
                match self.trial_fillet_batch(&[references], picks.leg_size, picks.leg_size2) {
                    Ok(trial) => {
                        row.stations = trial
                            .runs
                            .first()
                            .and_then(fitted_stations)
                            .or(row.stations);
                        if rows.iter().any(|other| {
                            other.reason.is_none()
                                && same_faces(&other.faces, &row.faces)
                                && other
                                    .stations
                                    .zip(row.stations)
                                    .is_some_and(|(a, b)| same_interval(a, b, 1e-7))
                        }) {
                            continue;
                        }
                    }
                    Err(reason) => row.reason = Some(reason),
                }
            }
            row.index = rows.len();
            rows.push(row);
        }
        Ok(WeldFaceReview {
            preview_key,
            review_distance_mm: reach,
            rows,
        })
    }

    pub fn apply_weld_faces(
        &mut self,
        picks: &WeldFacePicks,
        preview_key: &str,
        accepted: &[usize],
    ) -> Result<Value, String> {
        if let Some(reason) = self.history.locked() {
            return Err(reason.into());
        }
        if self.weld_face_preview_key(picks) != preview_key {
            return Err("The model or weld inputs changed. Review the batch again.".into());
        }
        let review = self.review_weld_faces(picks)?;
        let chosen: BTreeSet<_> = accepted.iter().copied().collect();
        if chosen.is_empty() || chosen.len() != accepted.len() {
            return Err("Choose one or more distinct seams from the current preview".into());
        }
        let references = chosen
            .into_iter()
            .map(|index| {
                let row = review
                    .rows
                    .get(index)
                    .ok_or_else(|| format!("No seam {index} in the current preview"))?;
                row.picks().ok_or_else(|| {
                    format!(
                        "{} and {} · {}",
                        row.faces[0],
                        row.faces[1],
                        row.reason.as_deref().unwrap_or("seam cannot be fitted")
                    )
                })
            })
            .collect::<Result<Vec<_>, _>>()?;
        let batch = self.trial_fillet_batch(&references, picks.leg_size, picks.leg_size2)?;
        self.commit_fillet_batch(batch)
    }
}
