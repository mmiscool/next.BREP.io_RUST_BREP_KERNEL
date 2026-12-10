//! CAD sessions on the server ([`crate::cad_sessions`]): starting, listing
//! and stopping them, and the proxy that is the browser's only way in.
//!
//! * `POST /api/cad/sessions {part, revision}` starts the caller's session
//!   for that revision, or answers the one already running. Needs the
//!   `cad-session` group (administrators have it).
//! * `GET /api/cad/sessions` lists the caller's; `?all=true` lists everyone's
//!   for an administrator. `GET /api/cad/sessions/<id>` is one, or why it
//!   ended. `DELETE /api/cad/sessions/<id>` stops it (its owner, or an
//!   administrator). Every page's top bar reads the caller's own list to show
//!   a running session, and ends it with the same `DELETE` (owner 2026-12-07).
//! * Starting and stopping are in the audit log (kind `cad-session`, actions
//!   `cad-session-start` and `cad-session-stop`, the detail saying who ended
//!   it); a session the limits close is not a person's act and is not logged.
//! * `GET /cad/s/<id>/` is the page that shows it; `stream.js`, `ws`,
//!   `uploads/<n>` and `downloads/<n>` under it go to the session's own
//!   `/stream/...` on loopback.
//!
//! # The proxy
//! Only the session's owner, signed in with a browser session, gets through:
//! another user's session answers exactly as a session that does not exist.
//! An administrator can stop any session but not enter it. The browser's own
//! `Authorization` (it sends none) and `Origin` are not forwarded; the PLM
//! checks the origin itself (the page's own, nothing else) and adds the
//! session's stream token, which never reaches the browser. The WebSocket is
//! an HTTP upgrade tunnelled byte for byte (hyper's upgrade on both sides),
//! so no frame is parsed here.

use axum::body::Body;
use axum::extract::{Path, Query, Request, State};
use axum::http::{header, HeaderMap, HeaderName, HeaderValue, Method, StatusCode};
use axum::response::{IntoResponse, Response};
use axum::Json;
use hyper_util::rt::TokioIo;
use serde::Deserialize;

use super::{identify, Shared};
use crate::cad_sessions::{self, StartRequest, Upstream};
use crate::Error;

#[derive(Debug, Deserialize)]
pub struct StartBody {
    pub part: String,
    pub revision: String,
}

#[derive(Debug, Default, Deserialize)]
pub struct ListQuery {
    #[serde(default)]
    pub all: bool,
}

fn config(db: &Shared) -> Result<cad_sessions::Config, Error> {
    db.security().config.cad_sessions.clone().ok_or_else(|| {
        Error::bad_request("CAD sessions on the server are not turned on here. The server's operator turns them on (--cad-sessions-executable).")
    })
}

/// Whether this server runs sessions at all, and whether `user` may start one.
pub fn offered(db: &Shared, headers: &HeaderMap) -> bool {
    db.security().config.cad_sessions.is_some() && identify(db, headers).is_ok_and(|i| i.user.can_start_cad_session())
}

/// `POST /api/cad/sessions`.
pub async fn start(State(db): State<Shared>, headers: HeaderMap, Json(body): Json<StartBody>) -> Result<Response, Error> {
    let identity = identify(&db, &headers)?;
    if identity.session.is_none() {
        return Err(Error::forbidden("a CAD session on the server is started from the PLM's page, signed in there"));
    }
    let user = identity.user;
    if !user.can_start_cad_session() {
        return Err(Error::forbidden(
            "You may not open parts in a CAD session on the server. An administrator can allow it (the cad-session group).",
        ));
    }
    let config = config(&db)?;
    let label = db.read(|state| {
        let part = state.part(&body.part)?;
        let revision = part.revisions.iter().find(|r| r.id == body.revision)?;
        Some(format!("{} rev {}", part.number, revision.label))
    });
    let Some(label) = label else {
        return Err(Error::not_found("part revision"));
    };
    // One session per user (owner 2026-12-03): with one running, the
    // revision opens in it as one more document (or, already open, becomes
    // the active one), and the user goes back to the same page.
    if let Some((id, upstream)) = db.cad_sessions().of_user(&user.id) {
        let key = format!("part/{}/rev/{}", body.part, body.revision);
        let body = serde_json::json!({ "key": key });
        let (status, answer) = control(&upstream, Method::POST, "/stream/control/open", Some(body), OPEN_WAIT).await?;
        if !status.is_success() {
            let why = answer["error"].as_str().unwrap_or("it did not say why");
            return Err(Error {
                status: if status == StatusCode::GATEWAY_TIMEOUT { status } else { StatusCode::UNPROCESSABLE_ENTITY },
                message: format!("Your CAD session could not open {label}: {why} The session is still running with the parts already open in it."),
            });
        }
        return Ok(Json(serde_json::json!({
            "id": id,
            "url": cad_sessions::page_url(&id),
            "rejoined": true,
            "opened": answer["name"],
        }))
        .into_response());
    }
    let (audit_label, audit_part) = (label.clone(), body.part.clone());
    let worker = db.clone();
    let id = tokio::task::spawn_blocking(move || {
        let db = worker;
        let mint = |session_id: &str| -> Result<(String, String), Error> {
            let (token, secret) = cad_sessions::session_token(&user.id, session_id, config.limits.max_life);
            let id = token.id.clone();
            db.mutate(move |state| {
                state.api_tokens.push(token);
                Ok(())
            })?;
            Ok((id, secret))
        };
        let revoke = |token_id: &str| {
            let _ = db.revoke_cad_session_tokens(Some(&[token_id.to_string()]));
        };
        let request = StartRequest {
            user_id: &user.id,
            username: &user.username,
            part_id: &body.part,
            revision_id: &body.revision,
            label: &label,
        };
        db.cad_sessions().start(&config, db.root(), request, &mint, &revoke)
    })
    .await
    .map_err(Error::internal)??;
    db.record("cad-session-start", session_entity(&id, &audit_label, &audit_part), "");
    Ok((StatusCode::CREATED, Json(serde_json::json!({ "id": id, "url": cad_sessions::page_url(&id), "rejoined": false }))).into_response())
}

/// `GET /api/cad/sessions`.
pub async fn list(State(db): State<Shared>, headers: HeaderMap, Query(query): Query<ListQuery>) -> Result<Response, Error> {
    let user = identify(&db, &headers)?.user;
    let all = query.all && user.is_admin();
    Ok(Json(serde_json::json!({
        "enabled": db.security().config.cad_sessions.is_some(),
        "sandbox": db.security().config.cad_sessions.as_ref().map(|c| c.sandbox),
        "may_start": user.can_start_cad_session(),
        "sessions": with_documents(&db, db.cad_sessions().list(&user.id, all)).await,
    }))
    .into_response())
}

/// `GET /api/cad/sessions/<id>`: the session, or why it ended.
pub async fn one(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Response, Error> {
    let user = identify(&db, &headers)?.user;
    let admin = user.is_admin();
    if let Some(view) = db.cad_sessions().list(&user.id, admin).into_iter().find(|v| v.id == id) {
        let view = with_documents(&db, vec![view]).await;
        return Ok(Json(serde_json::json!({ "session": view[0] })).into_response());
    }
    match db.cad_sessions().ended(&id, &user.id, admin) {
        Some(ended) => Ok(Json(serde_json::json!({ "ended": ended.reason })).into_response()),
        None => Err(Error::not_found("CAD session")),
    }
}

/// `DELETE /api/cad/sessions/<id>`.
pub async fn stop(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Result<Response, Error> {
    let user = identify(&db, &headers)?.user;
    let admin = user.is_admin();
    // Who ends it, for the session's page and the audit log: its owner from
    // the top bar or the session page, or an administrator from Settings.
    let view = db.cad_sessions().list(&user.id, admin).into_iter().find(|v| v.id == id);
    let by_owner = view.as_ref().is_some_and(|v| v.username == user.username);
    let reason = if by_owner { "Closed by you." } else { "Closed by an administrator." };
    let worker = db.clone();
    let stopping = id.clone();
    let token = tokio::task::spawn_blocking(move || worker.cad_sessions().stop(&stopping, &user.id, admin, reason))
        .await
        .map_err(Error::internal)?;
    let Some(token) = token else {
        return Err(Error::not_found("CAD session"));
    };
    db.revoke_cad_session_tokens(Some(&[token]))?;
    if let Some(view) = view {
        let detail = if by_owner {
            "ended by its owner".to_string()
        } else {
            format!("stopped by an administrator (the session was {}'s)", view.username)
        };
        db.record("cad-session-stop", session_entity(&id, &view.label, &view.part_id), detail);
    }
    Ok(Json(serde_json::json!({ "ok": true })).into_response())
}

/// A session as the audit log names it: its id, the revision it opened
/// first, under that part.
fn session_entity(id: &str, label: &str, part_id: &str) -> crate::model::EntityRef {
    crate::model::EntityRef { kind: "cad-session".into(), id: id.into(), label: label.into(), part_id: part_id.into() }
}

/// Every few seconds: the limits, and the tokens of sessions that ended.
pub fn spawn_ticker(db: Shared) {
    let Some(config) = db.security().config.cad_sessions.clone() else { return };
    tokio::spawn(async move {
        let mut tick = tokio::time::interval(std::time::Duration::from_secs(5));
        loop {
            tick.tick().await;
            let worker = db.clone();
            let limits = config.limits.clone();
            let ended = tokio::task::spawn_blocking(move || worker.cad_sessions().tick(&limits)).await.unwrap_or_default();
            if !ended.is_empty() {
                let _ = db.revoke_cad_session_tokens(Some(&ended));
            }
        }
    });
}

// ===========================================================================
// The page and the proxy
// ===========================================================================

/// The session `id`, if the request is its owner's browser. Anything else is
/// the same 404, so a URL says nothing about a session that is not yours.
fn owned(db: &Shared, headers: &HeaderMap, id: &str) -> Result<Upstream, Response> {
    let gone = || (StatusCode::NOT_FOUND, "No such CAD session. It may have been closed; open the part again from the PLM.").into_response();
    let Ok(identity) = identify(db, headers) else {
        return Err((StatusCode::UNAUTHORIZED, "Sign in to the PLM first.").into_response());
    };
    // A browser session only: an API token (an app, a script, another
    // session's own token) does not enter a streamed session.
    if identity.session.is_none() {
        return Err(gone());
    }
    db.cad_sessions().upstream(id, &identity.user.id).ok_or_else(gone)
}

/// The browser's `Origin`, when it is not this server's own page
/// ([`super::proxy::foreign_origin`]).
fn foreign_origin(db: &Shared, headers: &HeaderMap) -> bool {
    super::proxy::foreign_origin(db, headers)
}

/// `GET /cad/s/<id>/`: the page.
pub async fn page(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Response {
    if let Err(refusal) = owned(&db, &headers, &id) {
        return refusal;
    }
    let mut response = (
        [(header::CONTENT_TYPE, "text/html; charset=utf-8"), (header::CACHE_CONTROL, "no-store")],
        include_str!("../../web/cad-session.html"),
    )
        .into_response();
    response.headers_mut().insert(header::CONTENT_SECURITY_POLICY, HeaderValue::from_static(PAGE_POLICY));
    response
}

/// The page's policy: the PLM's, with the WebSocket named for the browsers
/// whose `'self'` does not cover `ws:`/`wss:`, and blob: images (a frame's
/// tiles decode through `createImageBitmap`, a download saves from a blob).
const PAGE_POLICY: &str = "default-src 'none'; script-src 'self'; style-src 'self'; img-src 'self' data: blob:; \
connect-src 'self' ws: wss:; font-src 'self'; form-action 'none'; frame-ancestors 'none'; base-uri 'none'";

/// `/cad/s/<id>` with no slash: to the page.
pub async fn page_redirect(Path(id): Path<String>) -> Response {
    axum::response::Redirect::to(&cad_sessions::page_url(&id)).into_response()
}

/// `GET /cad/s/<id>/stream.js`: the session's own client module, so page and
/// session always speak the same protocol.
pub async fn script(State(db): State<Shared>, headers: HeaderMap, Path(id): Path<String>) -> Response {
    let upstream = match owned(&db, &headers, &id) {
        Ok(upstream) => upstream,
        Err(refusal) => return refusal,
    };
    forward(&upstream, Method::GET, "/stream/stream.js", &HeaderMap::new(), Body::empty()).await
}

/// `POST /cad/s/<id>/uploads/<n>`.
pub async fn upload(State(db): State<Shared>, Path((id, n)): Path<(String, String)>, request: Request) -> Response {
    let headers = request.headers().clone();
    if foreign_origin(&db, &headers) {
        return (StatusCode::FORBIDDEN, "origin not allowed").into_response();
    }
    let upstream = match owned(&db, &headers, &id) {
        Ok(upstream) => upstream,
        Err(refusal) => return refusal,
    };
    if !n.chars().all(|c| c.is_ascii_alphanumeric()) {
        return StatusCode::NOT_FOUND.into_response();
    }
    forward(&upstream, Method::POST, &format!("/stream/uploads/{n}"), &headers, request.into_body()).await
}

/// `GET /cad/s/<id>/downloads/<n>`.
pub async fn download(State(db): State<Shared>, headers: HeaderMap, Path((id, n)): Path<(String, String)>) -> Response {
    if foreign_origin(&db, &headers) {
        return (StatusCode::FORBIDDEN, "origin not allowed").into_response();
    }
    let upstream = match owned(&db, &headers, &id) {
        Ok(upstream) => upstream,
        Err(refusal) => return refusal,
    };
    if !n.chars().all(|c| c.is_ascii_alphanumeric()) {
        return StatusCode::NOT_FOUND.into_response();
    }
    forward(&upstream, Method::GET, &format!("/stream/downloads/{n}"), &headers, Body::empty()).await
}

/// Headers passed on to the session, and back from it. Nothing else crosses:
/// not the cookie, not the browser's Authorization, not its Origin.
const REQUEST_HEADERS: &[HeaderName] = &[header::CONTENT_TYPE, header::CONTENT_LENGTH, header::ACCEPT];
const RESPONSE_HEADERS: &[HeaderName] = &[header::CONTENT_TYPE, header::CONTENT_LENGTH, header::CONTENT_DISPOSITION, header::CACHE_CONTROL];

async fn connect(upstream: &Upstream) -> Result<hyper::client::conn::http1::SendRequest<Body>, Response> {
    super::proxy::connect(upstream.port).await.map_err(|()| {
        (StatusCode::BAD_GATEWAY, "The CAD session is not answering. It may have stopped; open the part again from the PLM.").into_response()
    })
}

/// How long opening one more revision in a running session may take: the
/// app's own wait (90 s) plus the round trip.
const OPEN_WAIT: std::time::Duration = std::time::Duration::from_secs(95);
/// How long a list waits for a session to say which documents it has open.
const DOCUMENTS_WAIT: std::time::Duration = std::time::Duration::from_secs(2);

/// The server's own call to a session's app (`/stream/control/*`, which
/// needs the session's stream token and refuses any page): never a
/// browser's request, which [`proxy`] carries and which cannot reach these
/// routes. Answers the status and the JSON body (null when there is none).
async fn control(
    upstream: &Upstream,
    method: Method,
    path: &str,
    body: Option<serde_json::Value>,
    wait: std::time::Duration,
) -> Result<(StatusCode, serde_json::Value), Error> {
    let unreachable = || Error {
        status: StatusCode::BAD_GATEWAY,
        message: "Your CAD session is not answering. It may have stopped; open the part again in a moment.".into(),
    };
    let call = async {
        let mut sender = connect(upstream).await.map_err(|_| unreachable())?;
        let mut builder = upstream_request(upstream, method, path, Body::empty());
        let body = match body {
            Some(value) => {
                builder = builder.header(header::CONTENT_TYPE, "application/json");
                Body::from(value.to_string())
            }
            None => Body::empty(),
        };
        let request = builder.body(body).map_err(Error::internal)?;
        let response = sender.send_request(request).await.map_err(|_| unreachable())?;
        let status = response.status();
        let bytes = axum::body::to_bytes(Body::new(response.into_body()), 1 << 20).await.map_err(|_| unreachable())?;
        Ok((status, serde_json::from_slice(&bytes).unwrap_or(serde_json::Value::Null)))
    };
    match tokio::time::timeout(wait, call).await {
        Ok(answer) => answer,
        Err(_) => Err(Error {
            status: StatusCode::GATEWAY_TIMEOUT,
            message: "Your CAD session did not answer in time. The part may still open there.".into(),
        }),
    }
}

/// Each listed session with the documents open in it, as its app says; a
/// session that does not answer in time is listed with none.
async fn with_documents(db: &Shared, mut views: Vec<cad_sessions::View>) -> Vec<cad_sessions::View> {
    // Asked all at once: a list waits for the slowest, not their sum.
    let asks: Vec<_> = views
        .iter()
        .map(|view| {
            let upstream = db.cad_sessions().control_upstream(&view.id);
            tokio::spawn(async move {
                let upstream = upstream?;
                let (status, answer) = control(&upstream, Method::GET, "/stream/control/documents", None, DOCUMENTS_WAIT).await.ok()?;
                status.is_success().then(|| answer["open"].as_array().cloned()).flatten()
            })
        })
        .collect();
    for (view, ask) in views.iter_mut().zip(asks) {
        view.documents = ask.await.ok().flatten().unwrap_or_default();
    }
    views
}

fn upstream_request(upstream: &Upstream, method: Method, path: &str, body: Body) -> axum::http::request::Builder {
    let _ = body;
    axum::http::Request::builder()
        .method(method)
        .uri(path)
        .header(header::HOST, format!("127.0.0.1:{}", upstream.port))
        .header(header::AUTHORIZATION, format!("Bearer {}", upstream.stream_token))
}

async fn forward(upstream: &Upstream, method: Method, path: &str, headers: &HeaderMap, body: Body) -> Response {
    let mut sender = match connect(upstream).await {
        Ok(sender) => sender,
        Err(refusal) => return refusal,
    };
    let mut builder = upstream_request(upstream, method, path, Body::empty());
    for name in REQUEST_HEADERS {
        if let Some(value) = headers.get(name) {
            builder = builder.header(name, value);
        }
    }
    let Ok(request) = builder.body(body) else {
        return StatusCode::BAD_REQUEST.into_response();
    };
    let response = match sender.send_request(request).await {
        Ok(response) => response,
        Err(_) => return (StatusCode::BAD_GATEWAY, "The CAD session did not answer.").into_response(),
    };
    let (parts, incoming) = response.into_parts();
    let mut out = Response::new(Body::new(incoming));
    *out.status_mut() = parts.status;
    for name in RESPONSE_HEADERS {
        if let Some(value) = parts.headers.get(name) {
            out.headers_mut().insert(name.clone(), value.clone());
        }
    }
    out
}

/// `GET /cad/s/<id>/ws`: the session's WebSocket, tunnelled.
pub async fn ws(State(db): State<Shared>, Path(id): Path<String>, mut request: Request) -> Response {
    let headers = request.headers().clone();
    if foreign_origin(&db, &headers) {
        return (StatusCode::FORBIDDEN, "origin not allowed").into_response();
    }
    let upstream = match owned(&db, &headers, &id) {
        Ok(upstream) => upstream,
        Err(refusal) => return refusal,
    };
    let is_upgrade = headers
        .get(header::UPGRADE)
        .and_then(|v| v.to_str().ok())
        .is_some_and(|v| v.eq_ignore_ascii_case("websocket"));
    if !is_upgrade {
        return (StatusCode::BAD_REQUEST, "this is the session's WebSocket").into_response();
    }
    let client_side = hyper::upgrade::on(&mut request);
    let mut sender = match connect(&upstream).await {
        Ok(sender) => sender,
        Err(refusal) => return refusal,
    };
    let mut builder = upstream_request(&upstream, Method::GET, "/stream/ws", Body::empty())
        .header(header::CONNECTION, "Upgrade")
        .header(header::UPGRADE, "websocket");
    for name in [&header::SEC_WEBSOCKET_KEY, &header::SEC_WEBSOCKET_VERSION, &header::SEC_WEBSOCKET_PROTOCOL] {
        if let Some(value) = headers.get(name) {
            builder = builder.header(name, value);
        }
    }
    let Ok(forwarded) = builder.body(Body::empty()) else {
        return StatusCode::BAD_REQUEST.into_response();
    };
    let mut answer = match sender.send_request(forwarded).await {
        Ok(answer) => answer,
        Err(_) => return (StatusCode::BAD_GATEWAY, "The CAD session did not answer.").into_response(),
    };
    if answer.status() != StatusCode::SWITCHING_PROTOCOLS {
        return (StatusCode::BAD_GATEWAY, "The CAD session refused the connection.").into_response();
    }
    let session_side = hyper::upgrade::on(&mut answer);
    let mut response = Response::new(Body::empty());
    *response.status_mut() = StatusCode::SWITCHING_PROTOCOLS;
    for name in [&header::CONNECTION, &header::UPGRADE, &header::SEC_WEBSOCKET_ACCEPT, &header::SEC_WEBSOCKET_PROTOCOL, &header::SEC_WEBSOCKET_EXTENSIONS] {
        if let Some(value) = answer.headers().get(name) {
            response.headers_mut().insert(name.clone(), value.clone());
        }
    }
    let manager_db = db.clone();
    tokio::spawn(async move {
        let (Ok(client), Ok(session)) = tokio::join!(client_side, session_side) else { return };
        manager_db.cad_sessions().connected(&id, true);
        let mut client = TokioIo::new(client);
        let mut session = TokioIo::new(session);
        let _ = tokio::io::copy_bidirectional(&mut client, &mut session).await;
        manager_db.cad_sessions().connected(&id, false);
    });
    response
}
