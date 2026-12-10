//! The administrator's policy settings. Every signed-in user reads them — the
//! page needs to know whether "New revision" is open while a draft is — and
//! only an administrator changes them.

use axum::extract::State;
use axum::http::HeaderMap;
use axum::Json;

use super::{require_admin, require_user, Shared};
use crate::model::Settings;
use crate::Error;

pub async fn get(State(db): State<Shared>, headers: HeaderMap) -> Result<Json<serde_json::Value>, Error> {
    require_user(&db, &headers)?;
    Ok(Json(with_server_facts(&db, db.settings())))
}

/// The settings, plus what the server was started with that bears on them:
/// whether `--lock-script-editor` overrides the editor setting.
fn with_server_facts(db: &crate::db::Db, settings: Settings) -> serde_json::Value {
    let mut value = serde_json::to_value(settings).unwrap_or_default();
    if let Some(map) = value.as_object_mut() {
        map.insert(
            "script_editor_locked".into(),
            db.security().config.lock_script_editor.into(),
        );
        // What the command line says about project workspaces, so the page
        // can show the switch as the command line's when it is.
        let host = &db.security().config.project_workspaces;
        let mode = match host.mode {
            crate::project_workspaces::Mode::Forced => "forced",
            crate::project_workspaces::Mode::Forbidden => "forbidden",
            crate::project_workspaces::Mode::Setting => "setting",
        };
        map.insert("project_workspaces_mode".into(), mode.into());
        map.insert("project_workspaces_executable".into(), host.executable.is_some().into());
        map.insert("project_workspaces_limits_locked".into(), host.limits.is_some().into());
    }
    value
}

/// Merge the given settings; unknown keys and non-boolean values are refused
/// ([`crate::db::Db::update_settings`]).
pub async fn update(
    State(db): State<Shared>,
    headers: HeaderMap,
    Json(body): Json<serde_json::Value>,
) -> Result<Json<serde_json::Value>, Error> {
    require_admin(&db, &headers)?;
    let running = db.project_workspaces().running_projects();
    let settings = db.update_settings(&body)?;
    // Project workspaces turned off: the running ones stop now, each in the
    // audit log. The page warned how many there were. The ticker may stop
    // some first (it reads the setting every few seconds), so the answer
    // counts those that ran before this change and run no more.
    let mut value = with_server_facts(&db, settings);
    if super::projects::effective_config(&db).is_none() {
        super::projects::stop_every_hosted(&db, super::projects::TURNED_OFF).await;
        let stopped = running.iter().filter(|id| db.project_workspaces().upstream(id).is_none()).count();
        if let Some(map) = value.as_object_mut() {
            map.insert("project_workspaces_stopped".into(), stopped.into());
        }
    }
    Ok(Json(value))
}
