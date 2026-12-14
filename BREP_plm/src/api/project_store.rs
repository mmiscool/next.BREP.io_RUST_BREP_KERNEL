//! `/api/projects/<id>/store/*`: a hosted room's work in the PLM
//! ([`crate::project_store`]).
//!
//! Only the project's running room calls these, with its room token in
//! `X-PLM-Room-Token` ([`crate::project_workspaces::Manager::store_token_matches`]).
//! A browser, a person's API token or another project's room is refused: the
//! token is checked before anything is read. A write names the member it is
//! for (`member`, a username) and the agent that made it, if one did
//! (`agent`). The member must be an editor or the owner AND must have reached
//! this room through the PLM's proxy while it runs (the proxy, not the room,
//! says who a request is from). The room's agents can read the token (they
//! are not sandboxed): with it they reach this project's store and nothing
//! else, and can write only as a member who has the room open.
//!
//! * `GET  manifest`: every model and file, by path.
//! * `GET  file?path=`: the bytes (a model's document, a file's).
//! * `PUT  file?path=&member=[&agent=]`: save; a `*.nbrep` path saves a model
//!   (an `If-Match` content hash guards it), any other a file.
//! * `DELETE file?path=&member=[&agent=]`.
//! * `PUT  attach?model=&name=&member=[&agent=]`: an attachment on a model's part.
//! * `POST rename?path=&to=&member=`: move a model or file (a model's part keeps its number).
//! * `GET  updates?model=`: an assembly's placed children with something newer in the PLM.
//! * `POST update-child?model=&entry=&member=`: one placed child to its newest revision, saved.
//! * `PUT  run?id=`: the record of one run (the room's run history,
//!   [`crate::project_store::save_run_record`]); no member: a goal works on
//!   with nobody in the room.
//! * `GET  runs`: the project's run records, oldest first.
//! * `PUT  brief?id=`: keep one shared brief ([`crate::project_store::save_shared_brief`]).
//! * `GET  briefs`: the project's shared briefs.
//! * `PUT  agents`: keep the room's canvas agents ([`crate::project_store::save_canvas_agents`]).
//! * `GET  agents`: the project's canvas agents, or null.

use axum::body::Body;
use axum::extract::{Path, Query, State};
use axum::http::{header, HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::Json;
use serde::Deserialize;
use serde_json::json;

use super::Shared;
use crate::project_store::{self, Writer};
use crate::Error;

/// The header the room sends its token in.
pub const ROOM_TOKEN_HEADER: &str = "x-plm-room-token";

#[derive(Debug, Default, Deserialize)]
pub struct StoreQuery {
    #[serde(default)]
    pub path: String,
    #[serde(default)]
    pub member: String,
    #[serde(default)]
    pub agent: String,
    #[serde(default)]
    pub model: String,
    #[serde(default)]
    pub name: String,
    /// A parts-library entry of `model` (`update-child`).
    #[serde(default)]
    pub entry: String,
    /// `rename`: where `path` goes.
    #[serde(default)]
    pub to: String,
}

/// Refuse anything but the project's running room.
fn room(db: &Shared, headers: &HeaderMap, id: &str) -> Result<(), Error> {
    let sent = headers.get(ROOM_TOKEN_HEADER).and_then(|v| v.to_str().ok()).unwrap_or("");
    if sent.is_empty() || !db.project_workspaces().store_token_matches(id, sent) {
        return Err(Error { status: StatusCode::UNAUTHORIZED, message: "only the project's running workspace uses its store".into() });
    }
    Ok(())
}

fn writer(db: &Shared, id: &str, query: &StoreQuery) -> Result<Writer, Error> {
    if query.member.trim().is_empty() {
        return Err(Error::bad_request("a write names the member it is for"));
    }
    // The room names the member, but only one the PLM's proxy has seen in
    // this room: whoever holds the room token (any program in the room) can
    // write only as a member who has the room open in their browser.
    if !db.project_workspaces().has_member(id, query.member.trim()) {
        return Err(Error::forbidden(format!("'{}' has not opened this project's workspace", query.member.trim())));
    }
    db.store_writer(id, &query.member, &query.agent)
}

async fn blocking<T: Send + 'static>(work: impl FnOnce() -> Result<T, Error> + Send + 'static) -> Result<T, Error> {
    tokio::task::spawn_blocking(work).await.map_err(Error::internal)?
}

/// `GET /api/projects/<id>/store/manifest`.
pub async fn manifest(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let entries = db.store_manifest(&id)?;
    Ok(Json(json!({ "entries": entries })))
}

/// `GET /api/projects/<id>/store/file?path=`.
pub async fn read(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>) -> Result<Response, Error> {
    room(&db, &headers, &id)?;
    let worker = db.clone();
    let path = query.path.clone();
    let bytes = blocking(move || worker.store_read(&id, &path)).await?.ok_or_else(|| Error::not_found(format!("'{}' in the project", query.path)))?;
    Ok(([(header::CONTENT_TYPE, "application/octet-stream")], bytes).into_response())
}

/// `PUT /api/projects/<id>/store/file?path=&member=`.
pub async fn write(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>, body: Body) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let writer = writer(&db, &id, &query)?;
    let staged = super::attachments::receive_with_empty(&db, &headers, body, true).await?;
    let media_type = headers.get(header::CONTENT_TYPE).and_then(|v| v.to_str().ok()).unwrap_or("").to_string();
    let expected = headers.get(header::IF_MATCH).and_then(|v| v.to_str().ok()).map(|v| v.trim_matches('"').to_string());
    let worker = db.clone();
    let entry = blocking(move || {
        if project_store::is_model(&query.path) {
            let text = std::fs::read_to_string(&staged.path);
            let _ = std::fs::remove_file(&staged.path);
            let text = text.map_err(|_| Error::bad_request("a model must be a CAD document (UTF-8 JSON)"))?;
            worker.store_put_model(&id, &writer, &query.path, &text, expected.as_deref())
        } else {
            worker.store_put_file(&id, &writer, &query.path, &media_type, staged)
        }
    })
    .await?;
    Ok(Json(json!({ "entry": entry })))
}

/// `DELETE /api/projects/<id>/store/file?path=&member=`.
pub async fn remove(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let writer = writer(&db, &id, &query)?;
    let worker = db.clone();
    let removed = blocking(move || worker.store_remove(&id, &writer, &query.path)).await?;
    Ok(Json(json!({ "removed": removed })))
}

/// `PUT /api/projects/<id>/store/attach?model=&name=&member=`.
pub async fn attach(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>, body: Body) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let writer = writer(&db, &id, &query)?;
    let staged = super::attachments::receive(&db, &headers, body).await?;
    let media_type = headers.get(header::CONTENT_TYPE).and_then(|v| v.to_str().ok()).unwrap_or("").to_string();
    let worker = db.clone();
    let made = blocking(move || worker.store_attach(&id, &writer, &query.model, &query.name, &media_type, staged)).await?;
    Ok(Json(json!({ "attachment": made })))
}

/// `POST /api/projects/<id>/store/rename?path=&to=&member=`.
pub async fn rename(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let writer = writer(&db, &id, &query)?;
    let worker = db.clone();
    let entry = blocking(move || worker.store_rename(&id, &writer, &query.path, &query.to)).await?;
    Ok(Json(json!({ "entry": entry })))
}

/// `GET /api/projects/<id>/store/updates?model=`: the placed children of an
/// assembly with something newer. Changes nothing.
pub async fn updates(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let worker = db.clone();
    let children = blocking(move || worker.store_check_updates(&id, &query.model)).await?;
    Ok(Json(json!({ "children": children })))
}

/// `POST /api/projects/<id>/store/update-child?model=&entry=&member=`: one
/// placed child to its part's newest revision, and the assembly saved.
pub async fn update_child(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<StoreQuery>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let writer = writer(&db, &id, &query)?;
    let worker = db.clone();
    let entry = blocking(move || worker.store_update_child(&id, &writer, &query.model, &query.entry)).await?;
    Ok(Json(json!({ "entry": entry })))
}

/// `PUT /api/projects/<id>/store/run?id=<run>`: keep one run's record.
pub async fn save_run(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<RunQuery>, body: Body) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let bytes = axum::body::to_bytes(body, project_store::RUN_RECORD_MAX + 1).await.map_err(|_| Error {
        status: StatusCode::PAYLOAD_TOO_LARGE,
        message: format!("a run record is at most {} KB", project_store::RUN_RECORD_MAX / 1024),
    })?;
    let data = db.root().to_path_buf();
    blocking(move || project_store::save_run_record(&data, &id, &query.id, &bytes)).await?;
    Ok(Json(json!({ "saved": true })))
}

/// `GET /api/projects/<id>/store/runs`: the project's run records.
pub async fn runs(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let data = db.root().to_path_buf();
    let records = blocking(move || project_store::run_records(&data, &id)).await?;
    Ok(Json(json!({ "runs": records })))
}

/// `PUT /api/projects/<id>/store/brief?id=<brief>`: keep one shared brief.
pub async fn save_brief(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Query(query): Query<RunQuery>, body: Body) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let bytes = axum::body::to_bytes(body, project_store::SHARED_BRIEF_MAX + 1).await.map_err(|_| Error {
        status: StatusCode::PAYLOAD_TOO_LARGE,
        message: format!("a shared brief is at most {} KB", project_store::SHARED_BRIEF_MAX / 1024),
    })?;
    let data = db.root().to_path_buf();
    blocking(move || project_store::save_shared_brief(&data, &id, &query.id, &bytes)).await?;
    Ok(Json(json!({ "saved": true })))
}

/// `GET /api/projects/<id>/store/briefs`: the project's shared briefs.
pub async fn briefs(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let data = db.root().to_path_buf();
    let briefs = blocking(move || project_store::shared_briefs(&data, &id)).await?;
    Ok(Json(json!({ "briefs": briefs })))
}

/// `PUT /api/projects/<id>/store/agents`: keep the room's canvas agents.
pub async fn save_agents(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, body: Body) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let bytes = axum::body::to_bytes(body, project_store::CANVAS_AGENTS_MAX + 1).await.map_err(|_| Error {
        status: StatusCode::PAYLOAD_TOO_LARGE,
        message: format!("the canvas agents are at most {} MB", project_store::CANVAS_AGENTS_MAX / (1024 * 1024)),
    })?;
    let data = db.root().to_path_buf();
    blocking(move || project_store::save_canvas_agents(&data, &id, &bytes)).await?;
    Ok(Json(json!({ "saved": true })))
}

/// `GET /api/projects/<id>/store/agents`: the project's canvas agents, or null.
pub async fn agents(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Json<serde_json::Value>, Error> {
    room(&db, &headers, &id)?;
    let data = db.root().to_path_buf();
    let agents = blocking(move || project_store::canvas_agents(&data, &id)).await?;
    Ok(Json(json!({ "agents": agents })))
}

#[derive(Debug, Default, Deserialize)]
pub struct RunQuery {
    #[serde(default)]
    pub id: String,
}
