//! Projects over HTTP ([`crate::projects`]), their hosted workspaces
//! ([`crate::project_workspaces`]), and the proxy that is the browser's only
//! way into one.
//!
//! * `GET /api/projects[?archived=true]`, `POST /api/projects {name, description}`.
//! * `GET /api/projects/<id>`; `PATCH /api/projects/<id> {name?, description?,
//!   owner?, archived?}` (owner or administrator; `archived: true` archives
//!   and stops its workspace).
//! * `POST /api/projects/<id>/members {user, role}` adds a member or changes
//!   their role (`editor` | `viewer`); `DELETE /api/projects/<id>/members/<user>`.
//! * `POST /api/projects/<id>/links {kind, part?, revision?, entry?,
//!   attachment?, label?, note?}`; `DELETE /api/projects/<id>/links/<link>`.
//! * `GET /api/projects/<id>/workspace`: whether hosting is on, whether it
//!   runs, and what the caller may do. `POST` makes sure it runs and answers
//!   `{url}`: the room's address through this server with the caller's
//!   `#invite=` secret (owner or administrator: manager; editor: invite;
//!   viewer: viewer). `DELETE` stops it (owner or administrator).
//! * `/projects/<id>/workspace/...`: the room, any method, WebSockets
//!   included, with the prefix stripped, for the project's people signed in
//!   here with a browser session; anyone else gets the same 404 as for a
//!   project that does not exist.

use axum::extract::{Path, Query, Request, State};
use axum::http::{header, HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::Json;
use serde::Deserialize;
use serde_json::{json, Value};

use super::{blocking, identify, require_admin, require_user, Shared};
use crate::model::{EntityRef, ProjectRole};
use crate::project_workspaces;
use crate::projects::{workspace_secret_role, NewLink};
use crate::Error;

fn seq(db: &Shared) -> u64 {
    db.read(|state| state.seq)
}

#[derive(Debug, Default, Deserialize)]
pub struct ListQuery {
    #[serde(default)]
    pub archived: bool,
}

/// `GET /api/projects`.
pub async fn list(State(db): State<Shared>, headers: HeaderMap, Query(query): Query<ListQuery>) -> Result<Json<Value>, Error> {
    let user = require_user(&db, &headers)?;
    Ok(Json(json!({
        "projects": db.projects(&user, query.archived),
        "may_create": user.can_author(),
        "workspaces": effective_config(&db).is_some(),
        "seq": seq(&db),
    })))
}

#[derive(Debug, Deserialize)]
pub struct CreateBody {
    pub name: String,
    #[serde(default)]
    pub description: String,
}

/// `POST /api/projects`.
pub async fn create(State(db): State<Shared>, headers: HeaderMap, Json(body): Json<CreateBody>) -> Result<Response, Error> {
    let user = require_user(&db, &headers)?;
    let worker = db.clone();
    let project = blocking(move || worker.create_project(&user, &body.name, &body.description)).await?;
    Ok((StatusCode::CREATED, Json(json!({ "project": project, "seq": seq(&db) }))).into_response())
}

/// `GET /api/projects/<id>`.
pub async fn get(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Json<Value>, Error> {
    let user = require_user(&db, &headers)?;
    Ok(Json(json!({ "project": db.project(&user, &id)?, "seq": seq(&db) })))
}

/// `PATCH /api/projects/<id>`.
pub async fn update(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Json(fields): Json<Value>) -> Result<Json<Value>, Error> {
    let user = require_user(&db, &headers)?;
    let worker = db.clone();
    let target = id.clone();
    let project = blocking(move || worker.update_project(&user, &target, &fields)).await?;
    if project.archived {
        stop_hosted(&db, &id, "The project was archived.").await;
    }
    Ok(Json(json!({ "project": project, "seq": seq(&db) })))
}

#[derive(Debug, Deserialize)]
pub struct MemberBody {
    pub user: String,
    pub role: String,
}

/// `POST /api/projects/<id>/members`.
pub async fn set_member(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Json(body): Json<MemberBody>) -> Result<Json<Value>, Error> {
    let user = require_user(&db, &headers)?;
    let worker = db.clone();
    let project = blocking(move || worker.set_project_member(&user, &id, &body.user, &body.role)).await?;
    Ok(Json(json!({ "project": project, "seq": seq(&db) })))
}

/// `DELETE /api/projects/<id>/members/<user>`.
pub async fn remove_member(State(db): State<Shared>, headers: HeaderMap, Path((id, who)): Path<(String, String)>) -> Result<Response, Error> {
    let user = require_user(&db, &headers)?;
    let worker = db.clone();
    blocking(move || worker.remove_project_member(&user, &id, &who)).await?;
    Ok(super::ok_seq(&db))
}

/// `POST /api/projects/<id>/links`.
pub async fn add_link(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>, Json(body): Json<NewLink>) -> Result<Response, Error> {
    let user = require_user(&db, &headers)?;
    let worker = db.clone();
    let target = id.clone();
    let link = blocking(move || worker.add_project_link(&user, &target, &body)).await?;
    refresh_copies(&db, &id).await;
    Ok((StatusCode::CREATED, Json(json!({ "link": link, "seq": seq(&db) }))).into_response())
}

/// `DELETE /api/projects/<id>/links/<link>`.
pub async fn remove_link(State(db): State<Shared>, headers: HeaderMap, Path((id, link)): Path<(String, String)>) -> Result<Response, Error> {
    let user = require_user(&db, &headers)?;
    let worker = db.clone();
    let target = id.clone();
    blocking(move || worker.remove_project_link(&user, &target, &link)).await?;
    refresh_copies(&db, &id).await;
    Ok(super::ok_seq(&db))
}

/// A running workspace sees its links change at once: its `PLM/` copies are
/// written again. A failure is logged, not answered: the link changed.
async fn refresh_copies(db: &Shared, id: &str) {
    if db.project_workspaces().upstream(id).is_none() {
        return;
    }
    let (worker, id) = (db.clone(), id.to_string());
    let done = tokio::task::spawn_blocking(move || project_workspaces::materialise_project(&worker, &id)).await;
    if let Ok(Err(error)) = done {
        eprintln!("brep-plm: refreshing a project's PLM copies: {}", error.message);
    }
}

fn project_entity(db: &Shared, id: &str) -> EntityRef {
    let name = db.read(|state| state.projects.iter().find(|p| p.id == id).map(|p| p.name.clone())).unwrap_or_default();
    EntityRef { kind: "project".into(), id: id.into(), label: name, part_id: String::new() }
}

async fn stop_hosted(db: &Shared, id: &str, reason: &'static str) -> bool {
    let (worker, target) = (db.clone(), id.to_string());
    let stopped = tokio::task::spawn_blocking(move || worker.project_workspaces().stop(&target, reason)).await.unwrap_or(false);
    if stopped {
        db.record("workspace-stop", project_entity(db, id), reason);
    }
    stopped
}

// ===========================================================================
// The hosted workspace
// ===========================================================================

/// The workspaces' configuration now: the command line and the
/// administrator's setting together ([`project_workspaces::effective`]).
pub fn effective_config(db: &crate::db::Db) -> Option<project_workspaces::Config> {
    project_workspaces::effective(&db.security().config.project_workspaces, &db.settings())
}

fn config(db: &Shared) -> Result<project_workspaces::Config, Error> {
    effective_config(db).ok_or_else(|| {
        Error::bad_request("Project workspaces are turned off on this server. An administrator turns them on in Settings.")
    })
}

/// The origin browsers reach this server at: the operator's
/// `--project-workspaces-public-url`, else the request's own (`Host`, or with
/// `--trust-proxy` the forwarded host and scheme).
fn public_origin(db: &Shared, config: &project_workspaces::Config, headers: &HeaderMap) -> String {
    if let Some(origin) = &config.public_origin {
        return origin.trim_end_matches('/').to_string();
    }
    let server = &db.security().config;
    let scheme = if server.is_secure_request(headers) { "https" } else { "http" };
    let forwarded = server.trust_proxy.then(|| headers.get("x-forwarded-host").and_then(|v| v.to_str().ok())).flatten();
    let host = forwarded.or_else(|| headers.get(header::HOST).and_then(|v| v.to_str().ok())).unwrap_or("localhost");
    format!("{scheme}://{}", host.split(',').next().unwrap_or(host).trim())
}

/// `GET /api/projects/<id>/workspace`.
pub async fn workspace_status(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Json<Value>, Error> {
    let user = require_user(&db, &headers)?;
    let (role, archived) = db.project_access(&user, &id)?;
    // Whether the server's Codex is signed in (one sign-in for every
    // project, Settings, AI agents): a member's page says so before an agent
    // fails for want of it. Only the yes or no, never more.
    let enabled = effective_config(&db).is_some();
    let codex_signed_in = if enabled {
        let worker = db.clone();
        tokio::task::spawn_blocking(move || super::agents::codex_signed_in(&worker)).await.ok().flatten()
    } else {
        None
    };
    let manager = db.project_workspaces();
    Ok(Json(json!({
        "enabled": enabled,
        "codex_signed_in": codex_signed_in,
        "running": manager.upstream(&id).is_some(),
        "starting": manager.is_starting(&id),
        "status": manager.status(&id),
        "ended": manager.ended(&id),
        "archived": archived,
        "role": role,
        "joins_as": workspace_secret_role(role),
        "may_start": !archived,
        "may_stop": role == ProjectRole::Owner,
        "path": project_workspaces::path_prefix(&id),
    })))
}

/// `POST /api/projects/<id>/workspace`: make sure it runs; answer the
/// caller's way in.
pub async fn workspace_start(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Response, Error> {
    let identity = identify(&db, &headers)?;
    if identity.session.is_none() {
        return Err(Error::forbidden("a project workspace is opened from the PLM's page, signed in there"));
    }
    let user = identity.user;
    let (role, archived) = db.project_access(&user, &id)?;
    if archived {
        return Err(Error::conflict("This project is archived: its workspace does not start. Un-archive it first."));
    }
    let config = config(&db)?;
    let url = project_workspaces::public_url(&public_origin(&db, &config, &headers), &id);
    let worker = db.clone();
    let project = id.clone();
    let (upstream, started) = tokio::task::spawn_blocking(move || {
        let db = worker;
        let store = config.store_url.is_some();
        let prepare = |_: &project_workspaces::Paths| {
            // With the PLM store, the room's work lives in the project's folder.
            if store {
                db.project_folder(&project)?;
            }
            project_workspaces::materialise_project(&db, &project).map(|_| ())
        };
        db.project_workspaces().ensure(&config, db.root(), &project, &url, &prepare)
    })
    .await
    .map_err(Error::internal)??;
    if started {
        db.record("workspace-start", project_entity(&db, &id), "");
    }
    let which = workspace_secret_role(role);
    let path = project_workspaces::path_prefix(&id);
    Ok((
        if started { StatusCode::CREATED } else { StatusCode::OK },
        Json(json!({
            "url": format!("{path}#invite={}", upstream.secret(which)),
            "joins_as": which,
            "started": started,
        })),
    )
        .into_response())
}

/// `DELETE /api/projects/<id>/workspace`.
pub async fn workspace_stop(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Response, Error> {
    let user = require_user(&db, &headers)?;
    let (role, _) = db.project_access(&user, &id)?;
    if role != ProjectRole::Owner {
        return Err(Error::forbidden("only the project's owner or an administrator stops its workspace"));
    }
    if !stop_hosted(&db, &id, "Stopped by the project's owner or an administrator.").await {
        return Err(Error::not_found("running workspace"));
    }
    Ok(Json(json!({ "ok": true })).into_response())
}

/// Stop every running workspace, each audited.
pub(crate) async fn stop_every_hosted(db: &Shared, reason: &'static str) {
    for id in db.project_workspaces().running_projects() {
        stop_hosted(db, &id, reason).await;
    }
}

/// Why a workspace stops when workspaces are turned off.
pub(crate) const TURNED_OFF: &str = "Project workspaces were turned off on this server.";

/// Every few seconds: the limits, as they are now (an administrator may
/// change them, or turn workspaces off, at any time). Runs whenever the
/// server has the executable.
pub fn spawn_ticker(db: Shared) {
    if db.security().config.project_workspaces.executable.is_none() {
        return;
    }
    tokio::spawn(async move {
        let mut tick = tokio::time::interval(std::time::Duration::from_secs(5));
        loop {
            tick.tick().await;
            let Some(config) = effective_config(&db) else {
                // Turned off (the settings handler stops them at once; this
                // catches a start that raced the switch).
                stop_every_hosted(&db, TURNED_OFF).await;
                continue;
            };
            let worker = db.clone();
            let limits = config.limits;
            let ended = tokio::task::spawn_blocking(move || worker.project_workspaces().tick(&limits)).await.unwrap_or_default();
            for (id, reason) in ended {
                db.record("workspace-stop", project_entity(&db, &id), reason);
            }
        }
    });
}

/// `GET /api/admin/project-workspaces`: whether workspaces are on and why,
/// and every running one, for the Settings page. Administrators only. Never
/// the executable's path, the ports or the secrets.
pub async fn admin_overview(State(db): State<Shared>, headers: HeaderMap) -> Result<Json<Value>, Error> {
    require_admin(&db, &headers)?;
    let host = &db.security().config.project_workspaces;
    let manager = db.project_workspaces();
    let names: std::collections::HashMap<String, (String, usize)> = db.read(|state| {
        state.projects.iter().map(|p| (p.id.clone(), (p.name.clone(), p.members.len() + 1))).collect()
    });
    let workspaces: Vec<Value> = manager
        .running_projects()
        .into_iter()
        .filter_map(|id| {
            let status = manager.status(&id)?;
            let (name, members) = names.get(&id).cloned().unwrap_or_default();
            let recent = project_workspaces::MEMBER_RECENT.as_secs();
            let history = crate::project_store::run_history_size(db.root(), &id);
            Some(json!({
                "project": id,
                "name": name,
                "project_members": members,
                "started_at": status.started_at,
                "idle_seconds": status.idle_seconds,
                "memory_bytes": status.memory_bytes,
                "connected": status.members.iter().filter(|m| m.seconds_ago <= recent).map(|m| m.username.clone()).collect::<Vec<_>>(),
                "members_seen": status.members,
                "kept_alive_by_goal": status.kept_alive_by_goal,
                "run_history": { "runs": history.0, "bytes": history.1 },
                "canvas_agents_bytes": crate::project_store::canvas_agents_size(db.root(), &id),
            }))
        })
        .collect();
    let effective = effective_config(&db);
    let limits = effective.as_ref().map(|c| c.limits.clone()).or_else(|| host.limits.clone());
    Ok(Json(json!({
        "on": effective.is_some(),
        "forced": host.mode == project_workspaces::Mode::Forced,
        "forbidden": host.mode == project_workspaces::Mode::Forbidden,
        "has_executable": host.executable.is_some(),
        "hosts_rooms": host.hosts_rooms,
        "limits_from_command_line": host.limits.is_some(),
        "limits": limits.map(|l| json!({
            "total": l.total,
            "idle_minutes": l.idle.as_secs() / 60,
            "memory_mb": l.memory_bytes >> 20,
            "nice": l.nice,
        })),
        "public_url_fixed": host.public_origin.is_some(),
        "member_recent_seconds": project_workspaces::MEMBER_RECENT.as_secs(),
        "workspaces": workspaces,
    })))
}

// ===========================================================================
// The proxy
// ===========================================================================

/// The running workspace of project `id`, if the request is one of the
/// project's people in a browser signed in here. The room authenticates its
/// own members with `Authorization: Bearer <room secret>`, which would hide
/// the PLM's cookie from [`identify`]; only the cookie is asked here.
fn member_upstream(db: &Shared, headers: &HeaderMap, id: &str) -> Result<(project_workspaces::Upstream, String), Response> {
    use super::proxy::refusal;
    let gone = || refusal(StatusCode::NOT_FOUND, "No such project workspace.".into());
    let mut cookie_only = HeaderMap::new();
    if let Some(cookie) = headers.get(header::COOKIE) {
        cookie_only.insert(header::COOKIE, cookie.clone());
    }
    let Ok(identity) = identify(db, &cookie_only) else {
        return Err(refusal(StatusCode::UNAUTHORIZED, "Sign in to the PLM first, then open the project's workspace from its page.".into()));
    };
    match db.project_access(&identity.user, id) {
        Ok((_, false)) => {}
        _ => return Err(gone()),
    }
    let username = identity.user.username.clone();
    db.project_workspaces().upstream(id).map(|u| (u, username)).ok_or_else(|| {
        refusal(
            StatusCode::SERVICE_UNAVAILABLE,
            format!("The project's workspace is not running. Open it again from the project's page: /#/projects/{id}"),
        )
    })
}

/// The header that tells a room which PLM user a request is from: set by the
/// proxy alone (one a browser sends is replaced), so a save in the room names
/// its member ([`crate::project_store`]).
pub const MEMBER_HEADER: &str = "x-plm-user";

async fn proxy_to(db: Shared, id: String, mut request: Request) -> Response {
    let headers = request.headers().clone();
    let changes = crate::security::is_mutating(request.method());
    let websocket = super::proxy::is_websocket(&headers);
    if (changes || websocket) && super::proxy::foreign_origin(&db, &headers) {
        return super::proxy::refusal(StatusCode::FORBIDDEN, "origin not allowed".into());
    }
    let (upstream, username) = match member_upstream(&db, &headers, &id) {
        Ok(found) => found,
        Err(refusal) => return refusal,
    };
    db.project_workspaces().touch(&id, &username);
    request.headers_mut().remove(MEMBER_HEADER);
    if let Ok(value) = axum::http::HeaderValue::from_str(&username) {
        request.headers_mut().insert(MEMBER_HEADER, value);
    }
    // The raw path, not the extractor's decoded one: what the browser asked
    // for crosses as it was written, prefix stripped.
    let raw = request.uri().path();
    let rest = raw.find("/workspace/").map(|i| &raw[i + "/workspace".len()..]).unwrap_or("/");
    let path = match request.uri().query() {
        Some(query) => format!("{rest}?{query}"),
        None => rest.to_string(),
    };
    if websocket {
        let manager = db.clone();
        return super::proxy::tunnel(upstream.port, &path, request, move |open| manager.project_workspaces().connected(&id, open)).await;
    }
    super::proxy::forward(upstream.port, &path, request, "The project's workspace is not answering. It may have stopped; open it again from the project's page.").await
}

/// `/projects/<id>/workspace`: to the room's own address, with the slash.
pub async fn room_redirect(Path(id): Path<String>) -> Response {
    axum::response::Redirect::to(&project_workspaces::path_prefix(&id)).into_response()
}

/// `/projects/<id>/workspace/`.
pub async fn room_root(State(db): State<Shared>, Path(id): Path<String>, request: Request) -> Response {
    proxy_to(db, id, request).await
}

/// `/projects/<id>/workspace/<rest>`.
pub async fn room(State(db): State<Shared>, Path((id, _rest)): Path<(String, String)>, request: Request) -> Response {
    proxy_to(db, id, request).await
}

/// Whether `path` is a proxied project room (the guard keeps its own policy).
pub fn is_room_path(path: &str) -> bool {
    let mut parts = path.split('/');
    matches!((parts.next(), parts.next(), parts.next(), parts.next()), (Some(""), Some("projects"), Some(id), Some("workspace")) if !id.is_empty())
}
