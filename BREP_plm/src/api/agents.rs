//! The Settings page's AI agents card ([`crate::agents`]): Codex's state on
//! this server, and signing it in and out. Administrators only, every route:
//! the one-time code a sign-in shows is a secret.
//!
//! - `GET /api/admin/agents`: installed, version, signed in, the sign-in in
//!   progress (with its address and code while it waits).
//! - `POST /api/admin/agents/codex/sign-in`: start one (409 while one runs).
//! - `DELETE /api/admin/agents/codex/sign-in`: cancel it.
//! - `POST /api/admin/agents/codex/sign-out`: `codex logout`.
//!
//! The audit log records who started a sign-in or sign-out and how it ended,
//! in the server's own words; never the code or anything Codex printed.

use std::path::PathBuf;

use axum::extract::State;
use axum::http::{HeaderMap, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::Json;
use serde_json::{json, Value};

use super::{require_admin, Shared};
use crate::agents::{self, CodexHome};
use crate::db::Db;
use crate::Error;

/// The Codex home the workspaces use, as [`crate::project_workspaces`]
/// gives it to them.
pub fn codex_home(db: &Db) -> CodexHome {
    let host = &db.security().config.project_workspaces;
    agents::codex_home(&agents::shared_codex_home(db.root()), &host.pass_env, &|name| std::env::var_os(name))
}

/// The `codex` this server runs, if it has one.
pub fn codex_executable(db: &Db) -> Option<PathBuf> {
    agents::find_codex(db.security().config.codex.executable.as_deref(), std::env::var_os("PATH"))
}

/// Whether Codex is signed in here, for a project's members: `None` when the
/// server has no Codex or cannot tell. Blocking (cached for half a minute).
pub fn codex_signed_in(db: &Db) -> Option<bool> {
    let codex = codex_executable(db)?;
    let home = codex_home(db);
    if !home.from_operator {
        let _ = agents::ensure_private(&home.path);
    }
    match db.agents().login(Some(&codex), &home.path) {
        agents::Login::SignedIn { .. } => Some(true),
        agents::Login::SignedOut => Some(false),
        agents::Login::Unknown => None,
    }
}

fn overview(db: &Db) -> Value {
    let codex = codex_executable(db);
    let home = codex_home(db);
    // The server's own folder exists (0700) before Codex is asked about it.
    if !home.from_operator {
        let _ = agents::ensure_private(&home.path);
    }
    let status = db.agents().status(codex.as_deref(), &home);
    json!({ "codex": status })
}

pub async fn get(State(db): State<Shared>, headers: HeaderMap) -> Result<Json<Value>, Error> {
    require_admin(&db, &headers)?;
    let worker = db.clone();
    let value = tokio::task::spawn_blocking(move || overview(&worker)).await.map_err(Error::internal)?;
    Ok(Json(value))
}

pub async fn sign_in(State(db): State<Shared>, headers: HeaderMap) -> Result<Response, Error> {
    require_admin(&db, &headers)?;
    let Some(codex) = codex_executable(&db) else {
        return Err(Error::bad_request("Codex is not installed on this server."));
    };
    let home = codex_home(&db);
    let actor = crate::audit::current_actor();
    let recorder = db.clone();
    let ended_actor = actor.clone();
    let record = Box::new(move |words: &'static str| {
        crate::audit::as_actor(ended_actor.clone(), || recorder.record("agent-sign-in", agents::entity(), words));
    });
    let view = db.agents().start(&codex, &home.path, &db.security().config.codex, &actor, record)?;
    db.record("agent-sign-in", agents::entity(), "started");
    Ok((StatusCode::CREATED, Json(json!({ "sign_in": view }))).into_response())
}

pub async fn cancel(State(db): State<Shared>, headers: HeaderMap) -> Result<Json<Value>, Error> {
    require_admin(&db, &headers)?;
    if !db.agents().cancel() {
        return Err(Error::not_found("running Codex sign-in"));
    }
    let worker = db.clone();
    tokio::task::spawn_blocking(move || worker.agents().settle(std::time::Duration::from_secs(5)))
        .await
        .map_err(Error::internal)?;
    Ok(Json(json!({ "ok": true })))
}

pub async fn sign_out(State(db): State<Shared>, headers: HeaderMap) -> Result<Json<Value>, Error> {
    require_admin(&db, &headers)?;
    let Some(codex) = codex_executable(&db) else {
        return Err(Error::bad_request("Codex is not installed on this server."));
    };
    // Refused, not attempted: nothing to audit.
    if db.agents().signing_in() {
        return Err(Error::conflict("A Codex sign-in is running. Cancel it first."));
    }
    let home = codex_home(&db);
    let worker = db.clone();
    let result = tokio::task::spawn_blocking(move || worker.agents().sign_out(&codex, &home.path))
        .await
        .map_err(Error::internal)?;
    db.record("agent-sign-out", agents::entity(), if result.is_ok() { "signed out" } else { "failed" });
    result?;
    Ok(Json(json!({ "ok": true })))
}
