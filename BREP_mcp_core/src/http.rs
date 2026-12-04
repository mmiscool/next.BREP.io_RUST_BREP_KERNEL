//! The server over MCP's streamable HTTP transport, for an app that is already
//! running (`brep-app --mcp`): an agent connects to `http://127.0.0.1:<port>/mcp`
//! instead of launching a process. rmcp's transport is a tower service; hyper
//! serves it connection by connection on the listener the caller bound.
//!
//! Every request shares one [`ServerState`](crate::server::ServerState): the
//! session slot and the tool set are the same whichever connection asks, so a
//! client that lists tools sees the attached app's commands from its first
//! request. rmcp validates `Host` against loopback names by default, which is
//! the DNS-rebinding guard a local server needs; the listener itself is bound
//! by the caller (to 127.0.0.1 in the app).
//!
//! Every request also carries the loopback credential (D3, [`Credential`]):
//! `Authorization: Bearer <token>`, the token read from a 0600 file in the
//! app's config directory (`mcp-token`, created on first use), so another
//! local user — or a page in a browser — cannot drive the app. A request
//! with an `Origin` header must come from a loopback origin.
use crate::server::BrepServer;
use hyper_util::rt::TokioIo;
use hyper_util::service::TowerToHyperService;
use rmcp::transport::streamable_http_server::session::local::LocalSessionManager;
use rmcp::transport::{StreamableHttpServerConfig, StreamableHttpService};
use std::sync::Arc;
use tokio::net::TcpListener;

/// The URL agents are told to connect to for a server on `port`.
pub fn url(port: u16) -> String {
    format!("http://127.0.0.1:{port}/mcp")
}

/// Serve until the listener fails. Each accepted connection runs on its own
/// task; a connection error ends that connection only.
/// The largest request body the HTTP transport reads (contract §12).
pub const MAX_BODY_BYTES: usize = 1 << 20;

/// The loopback HTTP credential: a bearer token kept in a file only its
/// owner can read. The file outlives the server, so an agent configured once
/// keeps working; delete it to mint a new one.
///
/// Named tokens (`brep-mcp token issue <name>`) sit beside it, one owner-only
/// file each in [`Credential::named_dir`]. They are read on every request,
/// so a token issued is accepted at once and a token revoked (its file
/// deleted) is refused at once. The default token is held for the server's
/// life: deleting `mcp-token` takes effect at the next start. A token's name
/// is the scope of the `run` retry keys sent with it (`token:<name>`, the
/// default token's `token:default`).
#[derive(Clone)]
pub struct Credential {
    token: Arc<str>,
    named: Option<std::path::PathBuf>,
}

/// The key scope of an admitted HTTP request (`token:<name>`, plus
/// `/session:<id>` for a legacy session), carried in the request's
/// extensions to the tool call (`server::call_tool`).
#[derive(Clone, Debug)]
pub struct KeyScope(pub String);

/// A token name: 1 to 64 of `a-z 0-9 _ -`, starting with a letter or digit
/// (it is a file name), and not `default`.
pub fn token_name_problem(name: &str) -> Option<String> {
    let ok = !name.is_empty() && name.len() <= 64
        && name.bytes().all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_' || b == b'-')
        && name.bytes().next().is_some_and(|b| b.is_ascii_alphanumeric());
    if !ok { return Some(format!("`{name}` is not a token name: use 1 to 64 of a-z, 0-9, _ and -, starting with a letter or digit")); }
    (name == "default").then(|| "`default` is the token in the mcp-token file; give another name".into())
}

/// A fresh token: 256 random bits, base64url.
fn mint() -> String {
    let mut bytes = crate::cad::wire::random_128().to_vec();
    bytes.extend(crate::cad::wire::random_128());
    crate::cad::wire::b64url(&bytes)
}

/// Write `token` to a new owner-only file at `path`; an existing file is
/// never replaced.
fn write_new(path: &std::path::Path, token: &str) -> Result<(), std::io::Error> {
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    use std::io::Write as _;
    options.open(path).and_then(|mut f| f.write_all(format!("{token}\n").as_bytes()))
}

/// Constant-time equality of two byte strings of the same length.
fn same(given: &[u8], want: &[u8]) -> bool {
    given.len() == want.len() && given.iter().zip(want).fold(0u8, |acc, (a, b)| acc | (a ^ b)) == 0
}

impl std::fmt::Debug for Credential {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Credential(..)")
    }
}

/// The app's config directory, by the crate's one resolver
/// ([`crate::launch_state::config_dir`]: `brep_app::plm::config::app_config_dir`'s
/// rule), so `brep-app --mcp` and `brep-mcp serve --http` share one token.
///
/// With no `XDG_CONFIG_HOME`, `APPDATA` (Windows) or `HOME`, the token lives
/// in `./brep-app`, where the app's own config falls back to as well: a
/// server started without a home directory still starts, its token file is
/// owner-only, and `BREP_MCP_TOKEN_FILE` names another place. (A launch
/// profile, which `launch_state` refuses to write in the working directory, is
/// not a secret every start needs.)
fn config_dir() -> std::path::PathBuf {
    crate::launch_state::config_dir().unwrap_or_else(|| std::path::PathBuf::from(".").join("brep-app"))
}

impl Credential {
    /// Where the token lives: `BREP_MCP_TOKEN_FILE`, else `mcp-token` in the
    /// app's config directory.
    pub fn path() -> std::path::PathBuf {
        std::env::var_os("BREP_MCP_TOKEN_FILE").map(std::path::PathBuf::from).unwrap_or_else(|| config_dir().join("mcp-token"))
    }

    /// Where named tokens live: `mcp-tokens/` beside the default token file
    /// (beside `BREP_MCP_TOKEN_FILE` when that names it).
    pub fn named_dir() -> std::path::PathBuf {
        Self::named_dir_of(&Self::path())
    }

    fn named_dir_of(path: &std::path::Path) -> std::path::PathBuf {
        path.parent().map(std::path::Path::to_path_buf).unwrap_or_default().join("mcp-tokens")
    }

    /// The token at [`Self::path`], minted (256 random bits, owner-only file)
    /// when there is none, with the named tokens beside it. A file others may
    /// read is narrowed to its owner.
    pub fn load_or_create() -> Result<Credential, String> {
        Self::load_or_create_at(&Self::path())
    }

    /// Mint the named token `name` in `dir` (created owner-only) and return
    /// it: the one time it is shown. A name already issued is refused; an
    /// existing token is never printed.
    pub fn issue_named(dir: &std::path::Path, name: &str) -> Result<String, String> {
        if let Some(problem) = token_name_problem(name) { return Err(problem); }
        let mut builder = std::fs::DirBuilder::new();
        builder.recursive(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::DirBuilderExt;
            builder.mode(0o700);
        }
        builder.create(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        let path = dir.join(name);
        let token = mint();
        match write_new(&path, &token) {
            Ok(()) => Ok(token),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => Err(format!("a token named `{name}` exists ({}); revoke it first to issue a new one", path.display())),
            Err(e) => Err(format!("{}: {e}", path.display())),
        }
    }

    /// The named tokens' names in `dir`, sorted (never the tokens).
    pub fn list_named(dir: &std::path::Path) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(dir).into_iter().flatten().flatten()
            .filter_map(|e| e.file_name().into_string().ok())
            .filter(|n| token_name_problem(n).is_none())
            .collect();
        names.sort();
        names
    }

    /// Revoke the named token `name`: its file is deleted, and the next
    /// request that sends it is refused.
    pub fn revoke_named(dir: &std::path::Path, name: &str) -> Result<(), String> {
        if let Some(problem) = token_name_problem(name) { return Err(problem); }
        let path = dir.join(name);
        std::fs::remove_file(&path).map_err(|e| if e.kind() == std::io::ErrorKind::NotFound { format!("no token named `{name}`") } else { format!("{}: {e}", path.display()) })
    }

    /// The name of the token `given` matches: `default`, or a named token's.
    /// Every token is compared, in constant time each.
    fn name_of(&self, given: &str) -> Option<String> {
        let mut found = same(given.as_bytes(), self.token.as_bytes()).then(|| "default".to_string());
        if let Some(dir) = &self.named {
            for name in Self::list_named(dir) {
                let Ok(text) = std::fs::read_to_string(dir.join(&name)) else { continue };
                let token = text.trim();
                if token.len() >= 32 && same(given.as_bytes(), token.as_bytes()) && found.is_none() { found = Some(name); }
            }
        }
        found
    }

    /// [`Self::load_or_create`] for the token file at `path`.
    pub fn load_or_create_at(path: &std::path::Path) -> Result<Credential, String> {
        match std::fs::read_to_string(&path) {
            Ok(text) => {
                let token = text.trim();
                if token.len() < 32 {
                    return Err(format!("{}: the MCP token is shorter than 32 characters; delete the file to mint a new one", path.display()));
                }
                #[cfg(unix)]
                {
                    use std::os::unix::fs::PermissionsExt;
                    let mode = std::fs::metadata(&path).map_err(|e| format!("{}: {e}", path.display()))?.permissions().mode();
                    if mode & 0o077 != 0 {
                        std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o600)).map_err(|e| format!("{}: {e}", path.display()))?;
                    }
                }
                Ok(Credential { token: token.into(), named: Some(Self::named_dir_of(path)) })
            }
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                let token = mint();
                if let Some(dir) = path.parent() {
                    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
                }
                write_new(path, &token).map_err(|e| format!("{}: {e}", path.display()))?;
                Ok(Credential { token: token.into(), named: Some(Self::named_dir_of(path)) })
            }
            Err(e) => Err(format!("{}: {e}", path.display())),
        }
    }

    /// A credential with this token (a test's own).
    pub fn from_token(token: &str) -> Credential {
        Credential { token: token.into(), named: None }
    }

    /// This credential, with named tokens read from `dir` (a test's own).
    pub fn with_named_dir(mut self, dir: &std::path::Path) -> Credential {
        self.named = Some(dir.to_path_buf());
        self
    }

    pub fn token(&self) -> &str {
        &self.token
    }

    /// Why a request is refused, or the key scope it is admitted under: the
    /// bearer token must match the default token or a named one (compared in
    /// constant time), and an `Origin`, when a browser sends one, must be a
    /// loopback origin (§11). A legacy client's `Mcp-Session-Id` narrows the
    /// scope to its session.
    fn admit(&self, headers: &hyper::HeaderMap) -> Result<KeyScope, (hyper::StatusCode, &'static str)> {
        if let Some(refused) = self.refusal(headers) { return Err(refused); }
        let given = headers.get(hyper::header::AUTHORIZATION).and_then(|v| v.to_str().ok()).and_then(|v| v.strip_prefix("Bearer ")).unwrap_or("");
        let name = self.name_of(given).ok_or((hyper::StatusCode::UNAUTHORIZED, UNAUTHORIZED))?;
        let session = headers.get("mcp-session-id").and_then(|v| v.to_str().ok()).filter(|s| !s.is_empty() && s.len() <= 256);
        Ok(KeyScope(match session { Some(id) => format!("token:{name}/session:{id}"), None => format!("token:{name}") }))
    }

    /// The origin check of [`Self::admit`].
    fn refusal(&self, headers: &hyper::HeaderMap) -> Option<(hyper::StatusCode, &'static str)> {
        if let Some(origin) = headers.get(hyper::header::ORIGIN) {
            let origin = origin.to_str().unwrap_or("");
            let allowed = origin.parse::<hyper::Uri>().ok().is_some_and(|uri| {
                matches!(uri.scheme_str(), Some("http" | "https"))
                    && matches!(uri.host(), Some("127.0.0.1" | "localhost" | "[::1]"))
                    && uri.authority().is_some_and(|a| {
                        let host = uri.host().unwrap_or("");
                        a.as_str() == host || a.port_u16().is_some_and(|port| a.as_str() == format!("{host}:{port}"))
                    })
                    && matches!(uri.path(), "" | "/")
                    && uri.query().is_none()
            });
            if !allowed {
                return Some((hyper::StatusCode::FORBIDDEN, "origin not allowed: the BREP MCP server answers loopback origins only"));
            }
        }
        None
    }
}

const UNAUTHORIZED: &str = "missing or wrong bearer token: send `Authorization: Bearer <token>`, the token in the server's mcp-token file or one `brep-mcp token issue` printed";

pub async fn serve_http(server: BrepServer, listener: TcpListener, credential: Credential) -> Result<(), Box<dyn std::error::Error + Send + Sync>> {
    let state = server.state.clone();
    let service = StreamableHttpService::new(
        move || Ok(BrepServer { state: state.clone() }),
        Arc::new(LocalSessionManager::default()),
        // No SEP-1699 priming event. rmcp's default opens every reply stream
        // with an empty `data:` / `id: 0` / `retry: 3000` frame before the
        // JSON-RPC message, and a client that reads the first `data:` as the
        // reply parses "". There is no event store to resume from, so the
        // message is the first event of its stream.
        //
        // Request bodies are capped at MAX_BODY_BYTES (contract §12: 1 MiB,
        // refused before deserialisation — rmcp answers 413). A model bigger
        // than that goes in by path (`document_open`, `document_import`) or as
        // a STEP artifact, never inline.
        StreamableHttpServerConfig::default().with_sse_retry(None).with_max_request_body_bytes(MAX_BODY_BYTES),
    );
    loop {
        let (stream, _peer) = listener.accept().await?;
        let io = TokioIo::new(stream);
        let svc = TowerToHyperService::new(service.clone());
        let credential = credential.clone();
        let guarded = hyper::service::service_fn(move |req: hyper::Request<hyper::body::Incoming>| {
            let (refused, admitted) = match credential.admit(req.headers()) {
                Ok(scope) => {
                    let mut req = req;
                    req.extensions_mut().insert(scope);
                    (None, Some(hyper::service::Service::call(&svc, req)))
                }
                Err(refused) => (Some(refused), None),
            };
            async move {
                match (refused, admitted) {
                    (_, Some(reply)) => reply.await,
                    (Some((status, why)), None) => {
                        use http_body_util::BodyExt as _;
                        let body = http_body_util::Full::new(hyper::body::Bytes::from(why)).boxed();
                        let mut reply = hyper::Response::new(body);
                        *reply.status_mut() = status;
                        if status == hyper::StatusCode::UNAUTHORIZED {
                            reply.headers_mut().insert(hyper::header::WWW_AUTHENTICATE, hyper::header::HeaderValue::from_static("Bearer"));
                        }
                        Ok(reply)
                    }
                    (None, None) => unreachable!("admitted or refused"),
                }
            }
        });
        tokio::spawn(async move {
            if let Err(e) = hyper::server::conn::http1::Builder::new().serve_connection(io, guarded).await {
                eprintln!("brep-mcp http: {e}");
            }
        });
    }
}

