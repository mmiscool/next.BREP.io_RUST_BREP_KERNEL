//! Process views are evaluated on a transient request. Keep the complete feature
//! list for rollback, cache retention and persistent feature identity.
use super::{extract_id, features::weld::is_weld_type, HistoryRequest};
use serde::{Serialize, Deserialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum View {
    Prepared,
    AsWelded,
    #[default]
    AsMachined,
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct State {
    pub view: View,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub machining_start: Option<String>,
}

impl State {
    pub fn boundary<'a>(&self, features: impl Iterator<Item = (&'a str, &'a str)>) -> Result<Option<usize>, String> {
        let Some(start) = self.machining_start.as_deref() else { return Ok(None) };
        let mut found = None;
        let mut welded = false;
        for (i, (id, kind)) in features.enumerate() {
            if kind=="WELDMENT.CUT" && id!=start && found.is_none() {
                return Err("Machining must include the first weldment bore.".into());
            }
            if id == start {
                if !welded || start.is_empty() || found.is_some() {
                    return Err("Select a unique first machining feature after the last weld.".into());
                }
                found = Some(i);
            }
            if is_weld_type(kind) {
                if found.is_some() { return Err("Machining must start after the last weld.".into()); }
                welded = true;
            }
        }
        found.map(Some).ok_or_else(|| format!("Missing machining feature {start}. Reset the weldment boundary."))
    }
}

pub(super) fn project(request: &HistoryRequest) -> Result<Option<HistoryRequest>, String> {
    let Some(state) = &request.weldment else { return Ok(None) };
    if state.view == View::AsMachined { return Ok(None); }
    let start = state.boundary(request.features.iter().map(|f|
        (f.input_params["id"].as_str().unwrap_or_default(), f.feature_type.as_str())))?;
    let start = start.or_else(|| request.features.iter().position(|f|f.feature_type=="WELDMENT.CUT"));
    if start.is_none() && state.view == View::AsWelded { return Ok(None); }
    let mut active = request.clone();
    // A link refresh can re-enter history_pass with this same projection.
    active.weldment = None;
    if let Some(start) = start {
        let earlier = request.stop_before_id.as_ref().is_some_and(|stop|
            request.features[..start].iter().any(|f| extract_id(&f.input_params) == *stop));
        if !earlier { active.stop_before_id = Some(extract_id(&request.features[start].input_params)); }
    }
    if state.view == View::Prepared {
        for f in &mut active.features {
            if is_weld_type(&f.feature_type) {
                if let Some(params) = f.input_params.as_object_mut() {
                    params.insert("generateSolid".into(), false.into());
                }
            }
        }
    }
    Ok(Some(active))
}

