//! What the PLM's reverse proxies to loopback children share: the CAD
//! sessions' ([`super::cad_sessions`]) and the project workspaces'
//! ([`super::projects`]).
//!
//! * [`connect`]: an HTTP/1.1 client connection to `127.0.0.1:<port>`, with
//!   upgrades, so a WebSocket can be tunnelled byte for byte.
//! * [`foreign_origin`]: whether a browser request comes from a page other
//!   than this server's own (checked on every request that changes anything
//!   and on every WebSocket, since the cookie rides along).
//! * [`forward`]: a whole request, any method and path, to a child, and its
//!   answer back, minus the headers that are the PLM's own (the cookie, the
//!   hop-by-hop ones, `Set-Cookie` back), and [`tunnel`] for an upgrade.

use axum::body::Body;
use axum::extract::Request;
use axum::http::{header, HeaderMap, HeaderName, HeaderValue, StatusCode};
use axum::response::{IntoResponse, Response};
use hyper_util::rt::TokioIo;

use super::Shared;

/// An HTTP/1.1 connection to the child listening on loopback `port`.
pub async fn connect(port: u16) -> Result<hyper::client::conn::http1::SendRequest<Body>, ()> {
    let stream = tokio::net::TcpStream::connect(("127.0.0.1", port)).await.map_err(|_| ())?;
    let (sender, connection) = hyper::client::conn::http1::handshake(TokioIo::new(stream)).await.map_err(|_| ())?;
    tokio::spawn(async move {
        let _ = connection.with_upgrades().await;
    });
    Ok(sender)
}

/// The browser's `Origin`, when it is not this server's own page.
pub fn foreign_origin(db: &Shared, headers: &HeaderMap) -> bool {
    let Some(origin) = headers.get(header::ORIGIN).and_then(|v| v.to_str().ok()) else {
        // A browser always sends it on a WebSocket and a POST; anything
        // without it is not a page another site runs.
        return false;
    };
    let Some(host) = headers.get(header::HOST).and_then(|v| v.to_str().ok()) else { return true };
    let scheme_ok = |o: &str| o.strip_prefix("https://").or_else(|| o.strip_prefix("http://")) == Some(host);
    let forwarded = db.security().config.trust_proxy
        && headers
            .get("x-forwarded-host")
            .and_then(|v| v.to_str().ok())
            .is_some_and(|fh| origin.strip_prefix("https://").or_else(|| origin.strip_prefix("http://")) == Some(fh));
    !(scheme_ok(origin) || forwarded)
}

/// Whether the request asks for a WebSocket.
pub fn is_websocket(headers: &HeaderMap) -> bool {
    headers.get(header::UPGRADE).and_then(|v| v.to_str().ok()).is_some_and(|v| v.eq_ignore_ascii_case("websocket"))
}

/// Request headers that never cross to a child: the PLM's credentials and
/// the hop-by-hop ones. `Authorization` does cross: a project workspace
/// authenticates its own room members with it.
fn dropped_request_header(name: &HeaderName) -> bool {
    let n = name.as_str();
    matches!(
        n,
        "cookie" | "host" | "origin" | "referer" | "connection" | "keep-alive" | "proxy-authorization" | "proxy-connection" | "te"
            | "trailer" | "transfer-encoding" | "upgrade" | "forwarded" | "x-real-ip" | "x-csrf-token"
    ) || n.starts_with("x-forwarded-")
}

/// Response headers a child may not set on the PLM's origin.
fn dropped_response_header(name: &HeaderName) -> bool {
    matches!(name.as_str(), "set-cookie" | "connection" | "keep-alive" | "transfer-encoding" | "trailer" | "upgrade" | "proxy-authenticate")
}

/// Carry `request` to the child on `port` at `path` (with its query), and
/// the child's answer back. `unreachable` is what the browser reads when the
/// child does not answer.
pub async fn forward(port: u16, path: &str, request: Request, unreachable: &'static str) -> Response {
    let mut sender = match connect(port).await {
        Ok(sender) => sender,
        Err(()) => return (StatusCode::BAD_GATEWAY, unreachable).into_response(),
    };
    let (parts, body) = request.into_parts();
    let mut builder = axum::http::Request::builder().method(parts.method).uri(path).header(header::HOST, format!("127.0.0.1:{port}"));
    for (name, value) in &parts.headers {
        if !dropped_request_header(name) {
            builder = builder.header(name, value);
        }
    }
    let Ok(outgoing) = builder.body(body) else {
        return StatusCode::BAD_REQUEST.into_response();
    };
    let answer = match sender.send_request(outgoing).await {
        Ok(answer) => answer,
        Err(_) => return (StatusCode::BAD_GATEWAY, unreachable).into_response(),
    };
    let (parts, incoming) = answer.into_parts();
    let mut out = Response::new(Body::new(incoming));
    *out.status_mut() = parts.status;
    for (name, value) in &parts.headers {
        if !dropped_response_header(name) {
            out.headers_mut().append(name.clone(), value.clone());
        }
    }
    out
}

/// Tunnel a WebSocket `request` to the child on `port` at `path`. `opened`
/// is called with `true` once both sides are upgraded and with `false` when
/// the tunnel closes.
pub async fn tunnel(port: u16, path: &str, mut request: Request, opened: impl Fn(bool) + Send + 'static) -> Response {
    let headers = request.headers().clone();
    let client_side = hyper::upgrade::on(&mut request);
    let mut sender = match connect(port).await {
        Ok(sender) => sender,
        Err(()) => return (StatusCode::BAD_GATEWAY, "The workspace is not answering.").into_response(),
    };
    let mut builder = axum::http::Request::builder()
        .method(axum::http::Method::GET)
        .uri(path)
        .header(header::HOST, format!("127.0.0.1:{port}"))
        .header(header::CONNECTION, "Upgrade")
        .header(header::UPGRADE, "websocket");
    for (name, value) in &headers {
        if !dropped_request_header(name) {
            builder = builder.header(name, value);
        }
    }
    let Ok(forwarded) = builder.body(Body::empty()) else {
        return StatusCode::BAD_REQUEST.into_response();
    };
    let mut answer = match sender.send_request(forwarded).await {
        Ok(answer) => answer,
        Err(_) => return (StatusCode::BAD_GATEWAY, "The workspace did not answer.").into_response(),
    };
    if answer.status() != StatusCode::SWITCHING_PROTOCOLS {
        return (StatusCode::BAD_GATEWAY, "The workspace refused the connection.").into_response();
    }
    let child_side = hyper::upgrade::on(&mut answer);
    let mut response = Response::new(Body::empty());
    *response.status_mut() = StatusCode::SWITCHING_PROTOCOLS;
    for name in [&header::CONNECTION, &header::UPGRADE, &header::SEC_WEBSOCKET_ACCEPT, &header::SEC_WEBSOCKET_PROTOCOL, &header::SEC_WEBSOCKET_EXTENSIONS] {
        if let Some(value) = answer.headers().get(name) {
            response.headers_mut().insert(name.clone(), value.clone());
        }
    }
    tokio::spawn(async move {
        let (Ok(client), Ok(child)) = tokio::join!(client_side, child_side) else { return };
        opened(true);
        let mut client = TokioIo::new(client);
        let mut child = TokioIo::new(child);
        let _ = tokio::io::copy_bidirectional(&mut client, &mut child).await;
        opened(false);
    });
    response
}

/// A plain-text answer with no framing allowed, for a refusal on a proxied
/// path (the guard keeps a proxied answer's own policy).
pub fn refusal(status: StatusCode, text: String) -> Response {
    let mut response = (status, [(header::CONTENT_TYPE, "text/plain; charset=utf-8")], text).into_response();
    response.headers_mut().insert(header::CACHE_CONTROL, HeaderValue::from_static("no-store"));
    response
}
