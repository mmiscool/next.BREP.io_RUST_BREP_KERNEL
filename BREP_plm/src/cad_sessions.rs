//! CAD sessions that run on the server and stream to the user's browser
//! (owner 2026-12-02; plan in the lane record).
//!
//! The PLM owns every session. One session is one `brep-app --stream` child
//! process for one user (owner 2026-12-03: one per user). It starts with the
//! revision the user opened; each revision opened after it opens in the same
//! process as one more document (`POST /stream/control/open`, the app's
//! loopback control, which only the PLM's stream token reaches):
//!
//! * **Loopback only.** The child binds `127.0.0.1:0` and writes the port it
//!   got to a file; its stream token goes to another file (mode 0600). Neither
//!   leaves the server: the browser reaches the session only through the PLM's
//!   proxy (`api::cad_sessions`), which adds the token itself.
//! * **Its own home.** `<data>/cad-sessions/<id>/home` is the child's HOME, XDG
//!   directories and `--files-root`; the environment is cleared down to a short
//!   list, so no host configuration or PLM setting leaks in, and the app's
//!   recovery prompt never meets another session's work.
//! * **As the user.** The PLM mints the user an API token marked with the
//!   session ([`crate::model::ApiToken::cad_session`]), valid for the session's
//!   longest life and revoked when it ends. The app connects with it
//!   (`--plm-url`, `--plm-token-file`), so checkout, save and every lifecycle
//!   rule apply as on a desktop. A session token cannot manage tokens,
//!   passwords, users, settings or sessions ([`crate::security::scope_refusal`]).
//! * **No orphans: reaped, never re-adopted.** The child runs with
//!   `--stream-until-stdin-closes` on a pipe this process holds, and on Linux
//!   with a parent-death signal, so a PLM that dies (even by SIGKILL) takes its
//!   sessions with it. At start-up [`Manager::sweep`] deletes what a previous
//!   run left: session directories and session tokens.
//! * **Limits.** One session per user, sessions in total, an idle timeout (no browser
//!   connected), a longest life, a resident-memory cap and a nice level.
//!   [`Manager::tick`] enforces them; a start beyond a limit is refused with a
//!   sentence that says which.
//!
//! Off unless the operator names the executable (`--cad-sessions-executable`):
//! the server runs processes, so nothing in the browser can turn it on.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use serde::Serialize;

use crate::model::{ApiToken, TokenScope, Timestamp};
use crate::Error;

/// The directory under `--data` that holds the sessions.
pub const DIR: &str = "cad-sessions";

/// What the operator decides on the command line.
#[derive(Debug, Clone)]
pub struct Config {
    /// The `brep-app` the sessions run.
    pub executable: PathBuf,
    /// The PLM as the child reaches it (loopback): `http://127.0.0.1:<port>`.
    pub plm_url: String,
    pub limits: Limits,
    /// Run each session in [`crate::cad_sandbox`]. Off only when the operator
    /// says `--cad-sessions-unsandboxed`.
    pub sandbox: bool,
}

/// Every limit, on by default.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Limits {
    pub total: usize,
    /// A session with no browser connected this long ends.
    pub idle: Duration,
    /// A session ends this long after it started, however busy.
    pub max_life: Duration,
    /// Resident memory above this ends the session.
    pub memory_bytes: u64,
    /// The child's nice level (0-19, `--cad-sessions-nice`).
    pub nice: i32,
    /// How long a start may take to answer.
    pub start_timeout: Duration,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            total: 8,
            idle: Duration::from_secs(30 * 60),
            max_life: Duration::from_secs(12 * 3600),
            memory_bytes: 4 << 30,
            nice: 10,
            start_timeout: Duration::from_secs(60),
        }
    }
}

/// One running session.
struct Session {
    id: String,
    user_id: String,
    username: String,
    part_id: String,
    revision_id: String,
    label: String,
    port: u16,
    stream_token: String,
    api_token_id: String,
    dir: PathBuf,
    child: Child,
    /// Held, never written: closing it ends the child.
    stdin: Option<ChildStdin>,
    started: Instant,
    started_at: Timestamp,
    /// When the last browser connection closed, or the session started.
    idle_since: Instant,
    /// Browser connections open through the proxy now.
    clients: usize,
    /// The graphics adapter the app reported in its log (`None` until read).
    adapter: Option<serde_json::Value>,
}

/// A session as the API shows it. Never the token, the port or the paths.
#[derive(Debug, Clone, Serialize)]
pub struct View {
    pub id: String,
    pub username: String,
    pub part_id: String,
    pub revision_id: String,
    pub label: String,
    pub started_at: Timestamp,
    pub clients: usize,
    /// Resident memory now, in bytes (0 when unknown).
    pub memory_bytes: u64,
    /// The page that shows it.
    pub url: String,
    /// The documents open in it, as its app says (`title`, `key`, `dirty`,
    /// `active`); filled by the API, empty when the app did not answer.
    pub documents: Vec<serde_json::Value>,
    /// The graphics adapter it renders with, as the app reported it (`name`,
    /// `type`, `backend`, `driver`, `driverInfo`, `software`: true for a CPU
    /// rasteriser); null until the app has said.
    pub adapter: Option<serde_json::Value>,
}

/// What the proxy needs to reach a session: never sent to a browser.
#[derive(Debug, Clone)]
pub struct Upstream {
    pub port: u16,
    pub stream_token: String,
}

/// A session that ended and why, kept a while for its owner's page.
#[derive(Debug, Clone, Serialize)]
pub struct Ended {
    pub id: String,
    pub reason: String,
}

#[derive(Default)]
struct Inner {
    sessions: HashMap<String, Session>,
    ended: Vec<(String, Ended)>,
    /// Starts in flight per user (their children are not in `sessions` yet).
    starting: Vec<String>,
}

/// The server's sessions.
#[derive(Default)]
pub struct Manager(Mutex<Inner>);

/// What a start was asked for, checked by the caller against the store.
pub struct StartRequest<'a> {
    pub user_id: &'a str,
    pub username: &'a str,
    pub part_id: &'a str,
    pub revision_id: &'a str,
    pub label: &'a str,
}

/// The page a session is shown on.
pub fn page_url(id: &str) -> String {
    format!("/cad/s/{id}/")
}

impl Manager {
    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.0.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// The user's running session, if any, and how to reach its app: a
    /// further revision opens in it.
    pub fn of_user(&self, user_id: &str) -> Option<(String, Upstream)> {
        let inner = self.lock();
        inner
            .sessions
            .values()
            .filter(|s| s.user_id == user_id)
            .min_by_key(|s| s.started)
            .map(|s| (s.id.clone(), Upstream { port: s.port, stream_token: s.stream_token.clone() }))
    }

    /// How the server itself reaches session `id`'s app (its open documents
    /// for the lists): never for a browser's request, which goes through
    /// [`Manager::upstream`] and its owner check.
    pub fn control_upstream(&self, id: &str) -> Option<Upstream> {
        let inner = self.lock();
        inner.sessions.get(id).map(|s| Upstream { port: s.port, stream_token: s.stream_token.clone() })
    }

    /// Whether a new session for `user_id` fits the limits; the refusal says
    /// which one it hit. Reserves the slot: [`Manager::release`] or
    /// [`Manager::insert`] gives it back.
    fn reserve(&self, limits: &Limits, user_id: &str) -> Result<(), Error> {
        let mut inner = self.lock();
        let mine = inner.sessions.values().filter(|s| s.user_id == user_id).count()
            + inner.starting.iter().filter(|u| *u == user_id).count();
        // One session per user (owner 2026-12-03): a second part opens in it.
        if mine >= 1 && inner.starting.iter().any(|u| u == user_id) {
            return Err(Error::too_many(
                "Your CAD session on the server is still starting. Open the part again in a moment: it opens in that session.",
            ));
        }
        if mine >= 1 {
            return Err(Error::too_many(
                "You already have a CAD session on the server. Open the part again: it opens in that session.",
            ));
        }
        let all = inner.sessions.len() + inner.starting.len();
        if all >= limits.total {
            return Err(Error::too_many(format!(
                "The server is already running {all} CAD sessions, the most it allows at once. Try again when someone closes theirs, or ask an administrator."
            )));
        }
        inner.starting.push(user_id.to_string());
        Ok(())
    }

    fn release(&self, user_id: &str) {
        let mut inner = self.lock();
        if let Some(i) = inner.starting.iter().position(|u| u == user_id) {
            inner.starting.remove(i);
        }
    }

    fn insert(&self, session: Session) {
        let mut inner = self.lock();
        if let Some(i) = inner.starting.iter().position(|u| *u == session.user_id) {
            inner.starting.remove(i);
        }
        inner.sessions.insert(session.id.clone(), session);
    }

    /// Start a session: blocking (it waits for the child to listen), so an
    /// async caller runs it on a blocking thread. `mint` makes the user's
    /// session token and answers `(token id, secret)`; `revoke` takes a token
    /// id back when the start fails.
    pub fn start(
        &self,
        config: &Config,
        root: &Path,
        request: StartRequest<'_>,
        mint: &dyn Fn(&str) -> Result<(String, String), Error>,
        revoke: &dyn Fn(&str),
    ) -> Result<String, Error> {
        self.reserve(&config.limits, request.user_id)?;
        let result = self.launch(config, root, &request, mint, revoke);
        match result {
            Ok(session) => {
                let id = session.id.clone();
                self.insert(session);
                Ok(id)
            }
            Err(error) => {
                self.release(request.user_id);
                Err(error)
            }
        }
    }

    fn launch(
        &self,
        config: &Config,
        root: &Path,
        request: &StartRequest<'_>,
        mint: &dyn Fn(&str) -> Result<(String, String), Error>,
        revoke: &dyn Fn(&str),
    ) -> Result<Session, Error> {
        if !config.executable.is_file() {
            return Err(Error::bad_request(format!(
                "The CAD application this server runs sessions with is missing ({}). Tell the server's administrator.",
                config.executable.display()
            )));
        }
        let id = crate::auth::new_id();
        let dir = root.join(DIR).join(&id);
        let home = dir.join("home");
        for sub in [home.join(".config"), home.join(".local/share"), home.join(".cache"), dir.join("tmp")] {
            std::fs::create_dir_all(&sub).map_err(Error::internal)?;
        }
        private_dir(&dir)?;
        let (api_token_id, secret) = mint(&id)?;
        let cleanup = |dir: &Path| {
            revoke(&api_token_id);
            let _ = std::fs::remove_dir_all(dir);
        };
        let token_file = dir.join("plm-token");
        if let Err(error) = write_private(&token_file, secret.as_bytes()) {
            cleanup(&dir);
            return Err(Error::internal(error));
        }
        let stream_token_file = dir.join("stream-token");
        let port_file = dir.join("stream-port");
        let log = match std::fs::OpenOptions::new().create(true).append(true).open(dir.join("session.log")) {
            Ok(log) => log,
            Err(error) => {
                cleanup(&dir);
                return Err(Error::internal(error));
            }
        };
        let key = format!("part/{}/rev/{}", request.part_id, request.revision_id);
        let sandbox = if config.sandbox {
            let prepared = crate::cad_sandbox::url_port(&config.plm_url)
                .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidInput, format!("no port in {}", config.plm_url)))
                .and_then(|port| crate::cad_sandbox::Prepared::new(&config.executable, &dir, port));
            match prepared {
                Ok(prepared) => Some(prepared),
                Err(error) => {
                    cleanup(&dir);
                    return Err(Error::internal(format!("the CAD session sandbox: {error}")));
                }
            }
        } else {
            None
        };
        let mut command = Command::new(&config.executable);
        command
            .arg("--stream")
            .arg("127.0.0.1:0")
            .arg("--stream-token-file")
            .arg(&stream_token_file)
            .arg("--stream-port-file")
            .arg(&port_file)
            .arg("--stream-until-stdin-closes")
            .arg("--files-root")
            .arg(&home)
            .arg("--plm-url")
            .arg(&config.plm_url)
            .arg("--plm-token-file")
            .arg(&token_file)
            .arg("--plm-open")
            .arg(&key)
            .current_dir(&home)
            .env_clear()
            .env("HOME", &home)
            .env("XDG_CONFIG_HOME", home.join(".config"))
            .env("XDG_DATA_HOME", home.join(".local/share"))
            .env("XDG_CACHE_HOME", home.join(".cache"))
            .env("TMPDIR", dir.join("tmp"))
            .stdin(Stdio::piped())
            .stdout(log.try_clone().map_err(Error::internal)?)
            .stderr(log);
        // The rendering stack's own variables and nothing else of the host's.
        for name in PASSED_ENV {
            if let Some(value) = std::env::var_os(name) {
                command.env(name, value);
            }
        }
        command.env("PATH", std::env::var_os("PATH").unwrap_or_else(|| "/usr/bin:/bin".into()));
        child_setup(&mut command, config.limits.nice, sandbox);
        let mut child = match spawn_steady(command) {
            Ok(child) => child,
            Err(error) => {
                cleanup(&dir);
                return Err(Error::bad_request(format!("Could not start the CAD application: {error}")));
            }
        };
        let stdin = child.stdin.take();
        // Wait for the port and the token, or for the child to give up.
        let deadline = Instant::now() + config.limits.start_timeout;
        let ready = loop {
            if let (Ok(port), Ok(token)) = (std::fs::read_to_string(&port_file), std::fs::read_to_string(&stream_token_file)) {
                if let Ok(port) = port.trim().parse::<u16>() {
                    if port != 0 && !token.trim().is_empty() {
                        break Ok((port, token.trim().to_string()));
                    }
                }
            }
            if let Ok(Some(status)) = child.try_wait() {
                break Err(format!("the CAD application stopped as it started ({status})"));
            }
            if Instant::now() >= deadline {
                break Err(format!("the CAD application did not start within {} seconds", config.limits.start_timeout.as_secs()));
            }
            std::thread::sleep(Duration::from_millis(100));
        };
        let (port, stream_token) = match ready {
            Ok(ready) => ready,
            Err(why) => {
                drop(stdin);
                let _ = child.kill();
                let _ = child.wait();
                let tail = log_tail(&dir.join("session.log"));
                cleanup(&dir);
                eprintln!("brep-plm: CAD session start failed: {why}{tail}");
                return Err(Error::bad_request(format!("Could not start the CAD session: {why}.")));
            }
        };
        let now = Instant::now();
        Ok(Session {
            id,
            user_id: request.user_id.to_string(),
            username: request.username.to_string(),
            part_id: request.part_id.to_string(),
            revision_id: request.revision_id.to_string(),
            label: request.label.to_string(),
            port,
            stream_token,
            api_token_id,
            dir,
            child,
            stdin,
            started: now,
            started_at: crate::db::now(),
            idle_since: now,
            clients: 0,
            adapter: None,
        })
    }

    /// Where the proxy sends `user_id`'s request for session `id`. Another
    /// user's session is `None`, the same as no session: its existence is
    /// not told.
    pub fn upstream(&self, id: &str, user_id: &str) -> Option<Upstream> {
        let mut inner = self.lock();
        let session = inner.sessions.get(id).filter(|s| s.user_id == user_id)?;
        Some(Upstream { port: session.port, stream_token: session.stream_token.clone() })
    }

    /// A browser connection opened (`true`) or closed through the proxy.
    pub fn connected(&self, id: &str, open: bool) {
        let mut inner = self.lock();
        if let Some(session) = inner.sessions.get_mut(id) {
            if open {
                session.clients += 1;
            } else {
                session.clients = session.clients.saturating_sub(1);
                if session.clients == 0 {
                    session.idle_since = Instant::now();
                }
            }
        }
    }

    /// The sessions `user_id` may see: their own, or every one for an
    /// administrator (`all`).
    pub fn list(&self, user_id: &str, all: bool) -> Vec<View> {
        let mut inner = self.lock();
        for session in inner.sessions.values_mut().filter(|s| s.adapter.is_none()) {
            session.adapter = reported_adapter(&session.dir.join("session.log"));
        }
        let mut out: Vec<View> = inner
            .sessions
            .values()
            .filter(|s| all || s.user_id == user_id)
            .map(|s| View {
                id: s.id.clone(),
                username: s.username.clone(),
                part_id: s.part_id.clone(),
                revision_id: s.revision_id.clone(),
                label: s.label.clone(),
                started_at: s.started_at,
                clients: s.clients,
                memory_bytes: resident_bytes(s.child.id()),
                url: page_url(&s.id),
                documents: Vec::new(),
                adapter: s.adapter.clone(),
            })
            .collect();
        out.sort_by(|a, b| a.started_at.cmp(&b.started_at).then_with(|| a.id.cmp(&b.id)));
        out
    }

    /// Why `id` ended, if it did lately and was `user_id`'s.
    pub fn ended(&self, id: &str, user_id: &str, all: bool) -> Option<Ended> {
        let inner = self.lock();
        inner.ended.iter().find(|(owner, e)| e.id == id && (all || owner == user_id)).map(|(_, e)| e.clone())
    }

    /// Stop `id` if `user_id` owns it (or `admin`). Answers the token to
    /// revoke, or `None` when there was no such session for this caller.
    pub fn stop(&self, id: &str, user_id: &str, admin: bool, reason: &str) -> Option<String> {
        let session = {
            let mut inner = self.lock();
            let owned = inner.sessions.get(id).is_some_and(|s| admin || s.user_id == user_id);
            if !owned {
                return None;
            }
            let session = inner.sessions.remove(id)?;
            remember(&mut inner, &session, reason);
            session
        };
        Some(end(session))
    }

    /// Enforce the limits once; answers the tokens to revoke for every
    /// session that ended.
    pub fn tick(&self, limits: &Limits) -> Vec<String> {
        let mut ending = Vec::new();
        {
            let mut inner = self.lock();
            let mut why: Vec<(String, String)> = Vec::new();
            for session in inner.sessions.values_mut() {
                if let Ok(Some(status)) = session.child.try_wait() {
                    why.push((session.id.clone(), format!("The CAD application stopped ({status}).")));
                    continue;
                }
                let rss = resident_bytes(session.child.id());
                if rss > limits.memory_bytes {
                    why.push((session.id.clone(), format!(
                        "The session used {:.1} GB of memory, more than the {:.1} GB a session may use, and was closed. Unsaved work in it is lost.",
                        rss as f64 / (1u64 << 30) as f64,
                        limits.memory_bytes as f64 / (1u64 << 30) as f64
                    )));
                } else if session.started.elapsed() > limits.max_life {
                    why.push((session.id.clone(), format!(
                        "The session reached the longest a session may run ({} hours) and was closed.",
                        limits.max_life.as_secs() / 3600
                    )));
                } else if session.clients == 0 && session.idle_since.elapsed() > limits.idle {
                    why.push((session.id.clone(), format!(
                        "No browser was connected for {} minutes, so the session was closed.",
                        limits.idle.as_secs() / 60
                    )));
                }
            }
            for (id, reason) in why {
                if let Some(session) = inner.sessions.remove(&id) {
                    remember(&mut inner, &session, &reason);
                    ending.push(session);
                }
            }
        }
        ending.into_iter().map(end).collect()
    }

    /// Stop every session (server shutdown); answers the tokens to revoke.
    pub fn stop_all(&self) -> Vec<String> {
        let sessions: Vec<Session> = self.lock().sessions.drain().map(|(_, s)| s).collect();
        sessions.into_iter().map(end).collect()
    }

    /// Start-up: delete what an earlier run left in `<data>/cad-sessions`.
    /// Its children ended with it (stdin closed, parent-death signal), so
    /// nothing there is in use. Session tokens are revoked by the caller.
    pub fn sweep(root: &Path) -> usize {
        let dir = root.join(DIR);
        let mut removed = 0;
        if let Ok(entries) = std::fs::read_dir(&dir) {
            for entry in entries.flatten() {
                if std::fs::remove_dir_all(entry.path()).is_ok() {
                    removed += 1;
                }
            }
        }
        removed
    }
}

/// The variables a session keeps from the server's environment: the GPU and
/// software rasteriser selection, the locale. Nothing that names a PLM, a
/// credential or a home.
pub(crate) const PASSED_ENV: &[&str] = &[
    "LANG",
    "LC_ALL",
    "VK_ICD_FILENAMES",
    "VK_DRIVER_FILES",
    "WGPU_BACKEND",
    "WGPU_ADAPTER_NAME",
    "WGPU_POWER_PREF",
    "LIBGL_ALWAYS_SOFTWARE",
    "__EGL_VENDOR_LIBRARY_FILENAMES",
    "LD_LIBRARY_PATH",
    "BREP_STREAM_TRACE",
];

fn remember(inner: &mut Inner, session: &Session, reason: &str) {
    inner.ended.push((session.user_id.clone(), Ended { id: session.id.clone(), reason: reason.to_string() }));
    let excess = inner.ended.len().saturating_sub(64);
    inner.ended.drain(..excess);
}

/// End a session: close its stdin (the child's signal to quit), give it a
/// moment, kill it if it is still there, delete its directory. Answers its
/// token id.
fn end(mut session: Session) -> String {
    drop(session.stdin.take());
    let deadline = Instant::now() + Duration::from_secs(3);
    loop {
        match session.child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(50)),
            _ => {
                let _ = session.child.kill();
                let _ = session.child.wait();
                break;
            }
        }
    }
    let _ = std::fs::remove_dir_all(&session.dir);
    session.api_token_id
}

pub(crate) fn log_tail(path: &Path) -> String {
    let text = std::fs::read_to_string(path).unwrap_or_default();
    // The app prints its stream token on stdout; never echo those lines.
    let lines: Vec<&str> = text.lines().filter(|l| !l.contains("token")).collect();
    let tail = lines[lines.len().saturating_sub(8)..].join("\n    ");
    if tail.is_empty() { String::new() } else { format!("\n    {tail}") }
}

/// The adapter line the app writes once at start (`BREP-STREAM-ADAPTER
/// {json}`, brep-app's `stream::ADAPTER_PREFIX`), read from the head of the
/// session's log.
fn reported_adapter(log: &Path) -> Option<serde_json::Value> {
    use std::io::Read;
    let mut head = Vec::new();
    std::fs::File::open(log).ok()?.take(256 << 10).read_to_end(&mut head).ok()?;
    String::from_utf8_lossy(&head)
        .lines()
        .find_map(|line| line.strip_prefix("BREP-STREAM-ADAPTER "))
        .and_then(|json| serde_json::from_str(json).ok())
}

/// Resident memory of `pid` in bytes, from `/proc` (0 elsewhere or unknown).
pub fn resident_bytes(pid: u32) -> u64 {
    let Ok(status) = std::fs::read_to_string(format!("/proc/{pid}/status")) else { return 0 };
    status
        .lines()
        .find_map(|l| l.strip_prefix("VmRSS:"))
        .and_then(|v| v.trim().trim_end_matches("kB").trim().parse::<u64>().ok())
        .map_or(0, |kb| kb * 1024)
}

pub(crate) fn private_dir(dir: &Path) -> Result<(), Error> {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(dir, std::fs::Permissions::from_mode(0o700)).map_err(Error::internal)?;
    }
    let _ = dir;
    Ok(())
}

pub(crate) fn write_private(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    {
        use std::os::unix::fs::OpenOptionsExt;
        options.mode(0o600);
    }
    use std::io::Write;
    options.open(path)?.write_all(bytes)
}

/// Nice level, and on Linux the parent-death signal: a server that dies takes
/// the child with it even if the stdin pipe were inherited somewhere. Then the
/// sandbox, when there is one: it comes last, so nothing it forbids is needed
/// after it.
pub(crate) fn child_setup(command: &mut Command, nice: i32, sandbox: Option<crate::cad_sandbox::Prepared>) {
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        let nice = nice.clamp(0, 19);
        let mut sandbox = sandbox;
        // SAFETY: only async-signal-safe calls between fork and exec; the
        // sandbox was built in the parent and only makes system calls here.
        unsafe {
            command.pre_exec(move || {
                #[cfg(target_os = "linux")]
                {
                    libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGKILL);
                }
                libc::setpriority(libc::PRIO_PROCESS, 0, nice);
                if let Some(sandbox) = sandbox.as_mut() {
                    sandbox.apply_in_child()?;
                }
                Ok(())
            });
        }
    }
    #[cfg(not(unix))]
    let _ = (command, nice, sandbox);
}

/// Spawn `command` from one thread that lives as long as the server. The
/// parent-death signal follows the thread that forked, not the process: a
/// child forked on a tokio blocking thread was SIGKILLed when the pool retired
/// that thread after ten idle seconds.
pub(crate) fn spawn_steady(command: Command) -> std::io::Result<Child> {
    type Job = (Command, std::sync::mpsc::Sender<std::io::Result<Child>>);
    static SPAWNER: std::sync::OnceLock<Option<Mutex<std::sync::mpsc::Sender<Job>>>> = std::sync::OnceLock::new();
    let spawner = SPAWNER.get_or_init(|| {
        let (tx, rx) = std::sync::mpsc::channel::<Job>();
        std::thread::Builder::new()
            .name("cad-session-spawner".into())
            .spawn(move || {
                for (mut command, reply) in rx {
                    let _ = reply.send(command.spawn());
                }
            })
            .ok()
            .map(|_| Mutex::new(tx))
    });
    let Some(spawner) = spawner else {
        return Err(std::io::Error::other("the session spawner thread could not start"));
    };
    let (reply, answer) = std::sync::mpsc::channel();
    spawner
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
        .send((command, reply))
        .map_err(|_| std::io::Error::other("the session spawner thread stopped"))?;
    answer.recv().map_err(|_| std::io::Error::other("the session spawner thread stopped"))?
}

/// The API token a session acts with: the user's, full scope, ending with the
/// session's longest life, marked with the session.
pub fn session_token(user_id: &str, session_id: &str, max_life: Duration) -> (ApiToken, String) {
    let secret = crate::security::new_token_secret();
    let now = crate::db::now();
    let token = ApiToken {
        id: crate::auth::new_id(),
        user_id: user_id.to_string(),
        name: format!("CAD session {session_id}"),
        scope: TokenScope::Full,
        hash: crate::security::token_hash(&secret),
        prefix: secret.chars().take(crate::security::TOKEN_PREFIX.len() + 4).collect(),
        created_at: now,
        last_used_at: None,
        expires_at: Some(now + max_life.as_secs() + 60),
        desktop: None,
        cad_session: Some(session_id.to_string()),
    };
    (token, secret)
}

