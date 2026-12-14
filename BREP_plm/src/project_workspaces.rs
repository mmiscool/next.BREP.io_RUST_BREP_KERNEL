//! Each project's canvas workspace, hosted on the server (owner
//! 2026-12-04).
//!
//! One `brep-app --workspace` child per project, shared by everyone in
//! the project: that is the point, the members work on one canvas together.
//! Modelled on [`crate::cad_sessions`], with the differences that sharing
//! and persistence make:
//!
//! * **Its folder persists.** `<data>/projects/<id>/workspace` IS the
//!   project's canvas storage (board, notes, models, views). It is made on
//!   the first start and never removed, not at stop, not at the start-up
//!   sweep. Before every start the PLM writes its read-only copies of the
//!   project's linked records under `PLM/` there ([`materialise`]); nothing
//!   else in the folder is touched.
//!   With the PLM store (`--project-workspaces-plm-store`,
//!   [`crate::project_store`]) the room works instead in `run/work`, a working
//!   copy it fills from the PLM at start and that goes with `run/` at stop;
//!   `workspace/` is not used.
//! * **Its own home, which persists too.** `<data>/projects/<id>/home` is the
//!   child's HOME and XDG directories, so an agent CLI the host runs keeps its
//!   own configuration per project and no host configuration leaks in. The
//!   environment is cleared down to a short list ([`launch_spec`]), plus the
//!   variables the operator names with `--project-workspaces-pass-env`.
//! * **One Codex sign-in for all of them.** Every host gets the same
//!   `CODEX_HOME`, `<data>/agents/codex` ([`crate::agents`]), which an
//!   administrator signs in from the Settings page; an operator's own
//!   `CODEX_HOME`, passed on with `--project-workspaces-pass-env CODEX_HOME`,
//!   wins.
//! * **Run files are not kept.** `<data>/projects/<id>/run` holds the serve
//!   info (the port and the room's secrets, mode 0600) and `TMPDIR`; it is
//!   removed when the host ends and by [`Manager::sweep`] at start-up.
//!   `<data>/projects/<id>/host.log` is the last run's output.
//! * **Loopback only.** The child binds `127.0.0.1:0` and reports its port
//!   in the serve-info file. The browser reaches it only through the PLM's
//!   proxy (`/projects/<id>/workspace/...`, [`crate::api::projects`]), which
//!   lets in only the project's people, signed in to the PLM.
//! * **Its own MCP port.** When the host's agents need CAD it runs
//!   `$BREP_APP --mcp --mcp-port $BREP_MCP_PORT`; the default port would
//!   collide between projects, so each start is given a free loopback port
//!   no other hosted project holds.
//! * **No orphans.** `--until-stdin-closes` on a pipe this process holds, and
//!   on Linux a parent-death signal, as for CAD sessions; spawned from the
//!   same long-lived thread (`crate::cad_sessions::spawn_steady`).
//! * **Limits.** Workspaces running at once, an idle timeout (no request
//!   through the proxy and no open WebSocket for that long), a resident-memory
//!   cap on the host process itself, and a nice level. [`Manager::tick`]
//!   enforces them. There is no longest life: a project's room may run for
//!   days while people use it.
//! * **Not sandboxed.** A CAD session runs in [`crate::cad_sandbox`]; a
//!   workspace host does not, because its agents (Codex, Claude Code) need the
//!   network and their own tools. That is why it is off by default.
//! * **Who turns it on.** The operator names the program on the command line
//!   (`--project-workspaces-executable` or `--cad-sessions-executable`); an
//!   administrator then turns workspaces on and sets their limits on the
//!   Settings page ([`crate::model::Settings`]). The command line wins:
//!   `--project-workspaces` forces them on, `--no-project-workspaces` forbids
//!   them, and limits given there replace the page's. [`effective`] is the one
//!   place that combines the two.

use std::collections::HashMap;
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::model::Timestamp;
use crate::Error;

/// The directory under `--data` that holds every project's folders.
pub const DIR: &str = "projects";

/// What the command line says about turning workspaces on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mode {
    /// The administrator's setting decides (the default).
    #[default]
    Setting,
    /// `--project-workspaces`: on whatever the setting says.
    Forced,
    /// `--no-project-workspaces`: off whatever the setting says.
    Forbidden,
}

/// What the operator gives on the command line, kept whether or not
/// workspaces are on, so an administrator can turn them on without a restart.
#[derive(Debug, Clone, Default)]
pub struct Host {
    pub mode: Mode,
    /// The `brep-app` that would host them; `None`: workspaces cannot run.
    pub executable: Option<PathBuf>,
    pub public_origin: Option<String>,
    pub pass_env: Vec<String>,
    /// Limits given on the command line (any `--project-workspaces-*` limit
    /// flag): they replace the Settings page's.
    pub limits: Option<Limits>,
    /// Whether the executable lists the room host's command line
    /// ([`hosts_rooms`]), read once at start-up.
    pub hosts_rooms: bool,
    /// `--project-workspaces-plm-store`: the address a room reaches this
    /// server at to keep its work in the PLM ([`crate::project_store`]);
    /// `None`: rooms keep their work in their folder.
    pub store_url: Option<String>,
}

/// The workspaces' configuration now: the command line and the
/// administrator's settings together. `None` is off.
pub fn effective(host: &Host, settings: &crate::model::Settings) -> Option<Config> {
    let executable = host.executable.clone()?;
    let on = match host.mode {
        Mode::Forced => true,
        Mode::Forbidden => false,
        Mode::Setting => settings.project_workspaces_enabled,
    };
    on.then(|| Config {
        executable,
        public_origin: host.public_origin.clone(),
        pass_env: host.pass_env.clone(),
        limits: host.limits.clone().unwrap_or_else(|| Limits::from_settings(settings)),
        store_url: host.store_url.clone(),
    })
}

/// Whether `executable --help` lists the room host's command line
/// (`--workspace PROJECT ... --serve-info-file`). A build from before the
/// hosting contract, or another program, does not. Waits at most `wait`.
pub fn hosts_rooms(executable: &Path, wait: Duration) -> bool {
    let Ok(mut child) = Command::new(executable)
        .arg("--help")
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
    else {
        return false;
    };
    let Some(mut out) = child.stdout.take() else {
        let _ = child.kill();
        let _ = child.wait();
        return false;
    };
    let reader = std::thread::spawn(move || {
        use std::io::Read;
        let mut text = String::new();
        let _ = out.read_to_string(&mut text);
        text
    });
    let deadline = Instant::now() + wait;
    loop {
        match child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(50)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                return false;
            }
        }
    }
    let text = reader.join().unwrap_or_default();
    text.contains("--workspace PROJECT") && text.contains("--serve-info-file")
}

/// What the operator decides on the command line.
#[derive(Debug, Clone)]
pub struct Config {
    /// The `brep-app` that hosts the workspaces (and that the host runs for
    /// CAD, as `BREP_APP`).
    pub executable: PathBuf,
    /// The origin browsers reach the PLM at (`https://plm.example`), when
    /// the operator names it (`--project-workspaces-public-url`). Without it
    /// the origin of the request that starts a workspace is used.
    pub public_origin: Option<String>,
    /// Variables of the server's environment passed to the host besides the
    /// fixed list (`--project-workspaces-pass-env`): typically an agent's API
    /// key.
    pub pass_env: Vec<String>,
    pub limits: Limits,
    /// Rooms keep their work in the PLM, reached at this address
    /// ([`Host::store_url`]).
    pub store_url: Option<String>,
}

/// Every limit, on by default.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Limits {
    /// Workspaces running at once, all projects.
    pub total: usize,
    /// A workspace nobody has used through the proxy this long stops.
    pub idle: Duration,
    /// Resident memory of the host process above this stops it.
    pub memory_bytes: u64,
    /// The host's nice level (0-19).
    pub nice: i32,
    /// How long a start may take to report its port.
    pub start_timeout: Duration,
}

impl Default for Limits {
    fn default() -> Self {
        Limits {
            total: 8,
            idle: Duration::from_secs(60 * 60),
            memory_bytes: 8 << 30,
            nice: 10,
            start_timeout: Duration::from_secs(60),
        }
    }
}

impl Limits {
    /// The administrator's limits ([`crate::model::Settings`]); the start
    /// timeout is not theirs to set.
    pub fn from_settings(settings: &crate::model::Settings) -> Limits {
        Limits {
            total: settings.project_workspaces_total.max(1) as usize,
            idle: Duration::from_secs(settings.project_workspaces_idle_minutes.max(1).saturating_mul(60)),
            memory_bytes: settings.project_workspaces_memory_mb.max(1).saturating_mul(1 << 20),
            nice: settings.project_workspaces_nice.min(19) as i32,
            ..Limits::default()
        }
    }
}

/// Where one project's files are.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Paths {
    /// `<data>/projects/<id>`.
    pub root: PathBuf,
    /// The canvas folder the host serves (persists).
    pub workspace: PathBuf,
    /// The host's HOME (persists).
    pub home: PathBuf,
    /// Run files, removed when the host ends.
    pub run: PathBuf,
    pub serve_info: PathBuf,
    /// The room token's file (mode 0600), with the PLM store on.
    pub store_token: PathBuf,
    pub log: PathBuf,
    /// The server's shared Codex home, `<data>/agents/codex`
    /// ([`crate::agents::shared_codex_home`]): every project's host uses it
    /// unless the operator passes their own `CODEX_HOME`.
    pub codex_home: PathBuf,
}

/// The folders of project `id` under the data directory `data`. The id is
/// the server's own (`auth::new_id`), but it names a directory, so anything
/// else is refused.
pub fn paths(data: &Path, id: &str) -> Result<Paths, Error> {
    if id.is_empty() || id.len() > 64 || !id.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_') {
        return Err(Error::bad_request("not a project id"));
    }
    let root = data.join(DIR).join(id);
    Ok(Paths {
        workspace: root.join("workspace"),
        home: root.join("home"),
        run: root.join("run"),
        serve_info: root.join("run").join("serve-info.json"),
        store_token: root.join("run").join("plm-store-token"),
        log: root.join("host.log"),
        codex_home: crate::agents::shared_codex_home(data),
        root,
    })
}

/// With the PLM store, the folder the room works in: a working copy under
/// `run/`, filled from the PLM at start and removed with `run/` when the room
/// ends ([`crate::project_store`]). The project's `workspace/` is not used.
pub fn working_copy(paths: &Paths) -> PathBuf {
    paths.run.join("work")
}

/// The address the room is reached at through the PLM: `origin` +
/// `/projects/<id>/workspace/`.
pub fn public_url(origin: &str, id: &str) -> String {
    format!("{}{}", origin.trim_end_matches('/'), path_prefix(id))
}

/// The PLM path the room is served under.
pub fn path_prefix(id: &str) -> String {
    format!("/projects/{id}/workspace/")
}

/// The variables that tell a room to keep its work in the PLM
/// (`BREP_workspace`'s store): the server's address, the project and the
/// file holding the room token ([`Manager::store_token_matches`]).
pub const STORE_URL_VAR: &str = "BREP_PLM_STORE_URL";
pub const STORE_PROJECT_VAR: &str = "BREP_PLM_STORE_PROJECT";
pub const STORE_TOKEN_FILE_VAR: &str = "BREP_PLM_STORE_TOKEN_FILE";

/// The variable the room reads for the words its agent error says when Codex
/// is not signed in (`BREP_workspace::agent::codex::SIGN_IN_HINT_VAR`).
pub const CODEX_SIGN_IN_HINT_VAR: &str = "BREP_CODEX_SIGN_IN_HINT";

/// Those words: one sign-in serves every project, from Settings, AI agents.
pub const CODEX_SIGN_IN_HINT: &str = "Codex is not signed in on this server: an administrator signs it in under Settings, AI agents.";

/// The command a start runs, built without touching the system so a test can
/// read it.
#[derive(Debug, Clone)]
pub struct Launch {
    pub program: PathBuf,
    pub args: Vec<OsString>,
    /// The whole environment (it is cleared first).
    pub env: Vec<(OsString, OsString)>,
    pub current_dir: PathBuf,
}

/// The variables the host keeps from the server's environment: the CAD
/// app's rendering stack and the locale, as a CAD session does
/// ([`crate::cad_sessions`]), and `PATH`, so the agent CLIs installed on the
/// server are found.
fn passed_env() -> impl Iterator<Item = &'static str> {
    crate::cad_sessions::PASSED_ENV.iter().copied()
}

/// Build the host's command line and environment. `host_env` reads the
/// server's environment (a test passes its own).
pub fn launch_spec(config: &Config, paths: &Paths, public_url: &str, mcp_port: u16, host_env: &dyn Fn(&str) -> Option<OsString>) -> Launch {
    let args: Vec<OsString> = vec![
        "--workspace".into(),
        paths.workspace.clone().into(),
        "127.0.0.1:0".into(),
        "--public-url".into(),
        public_url.into(),
        "--embed-same-origin".into(),
        "--serve-info-file".into(),
        paths.serve_info.clone().into(),
        "--until-stdin-closes".into(),
    ];
    let mut env: Vec<(OsString, OsString)> = vec![
        ("HOME".into(), paths.home.clone().into()),
        ("XDG_CONFIG_HOME".into(), paths.home.join(".config").into()),
        ("XDG_DATA_HOME".into(), paths.home.join(".local/share").into()),
        ("XDG_CACHE_HOME".into(), paths.home.join(".cache").into()),
        ("TMPDIR".into(), paths.run.join("tmp").into()),
        ("PATH".into(), host_env("PATH").unwrap_or_else(|| "/usr/bin:/bin".into())),
        ("BREP_APP".into(), config.executable.clone().into()),
        ("BREP_MCP_PORT".into(), mcp_port.to_string().into()),
    ];
    // The PLM store: where the room keeps its work, which project it is, and
    // the room token's file. Set only here, never passed through.
    if let Some(url) = &config.store_url {
        let project = paths.root.file_name().map(|n| n.to_os_string()).unwrap_or_default();
        env.push((STORE_URL_VAR.into(), url.into()));
        env.push((STORE_PROJECT_VAR.into(), project));
        env.push((STORE_TOKEN_FILE_VAR.into(), paths.store_token.clone().into()));
    }
    let mut names: Vec<&str> = passed_env().collect();
    names.extend(config.pass_env.iter().map(String::as_str));
    for name in names {
        // The ones set above are the PLM's to decide, whatever is asked.
        if env.iter().any(|(k, _)| k == name) {
            continue;
        }
        if let Some(value) = host_env(name) {
            env.push((name.into(), value));
        }
    }
    // One Codex sign-in for every project: the server's shared home, unless
    // the operator passes their own (added above, and it wins).
    let codex = crate::agents::codex_home(&paths.codex_home, &config.pass_env, host_env);
    if !env.iter().any(|(k, _)| k == "CODEX_HOME") {
        env.push(("CODEX_HOME".into(), codex.path.into()));
    }
    // What the room's own agent error says when Codex is not signed in.
    env.push((CODEX_SIGN_IN_HINT_VAR.into(), CODEX_SIGN_IN_HINT.into()));
    Launch { program: config.executable.clone(), args, env, current_dir: paths.workspace.clone() }
}

/// What the host writes to `--serve-info-file` once it listens.
#[derive(Debug, Clone, Deserialize)]
pub struct ServeInfo {
    pub port: u16,
    pub invite: String,
    pub manager: String,
    pub viewer: String,
    #[serde(default)]
    pub link: String,
    #[serde(default)]
    pub manager_link: String,
}

/// The serve-info file, once it is complete.
pub fn read_serve_info(path: &Path) -> Option<ServeInfo> {
    let text = std::fs::read_to_string(path).ok()?;
    let info: ServeInfo = serde_json::from_str(&text).ok()?;
    (info.port != 0 && !info.invite.is_empty() && !info.manager.is_empty() && !info.viewer.is_empty()).then_some(info)
}

/// How the proxy reaches a running host, and the room's secrets: never sent
/// to a browser except the one secret its role joins with.
#[derive(Debug, Clone)]
pub struct Upstream {
    pub port: u16,
    pub invite: String,
    pub manager: String,
    pub viewer: String,
}

impl Upstream {
    /// The secret `which` (`manager`, `invite` or `viewer`).
    pub fn secret(&self, which: &str) -> &str {
        match which {
            "manager" => &self.manager,
            "invite" => &self.invite,
            _ => &self.viewer,
        }
    }
}

/// A running workspace as the API shows it: never the secrets or the port.
#[derive(Debug, Clone, Serialize)]
pub struct Status {
    pub started_at: Timestamp,
    /// WebSockets open through the proxy now.
    pub clients: usize,
    /// Seconds since the last request through the proxy.
    pub idle_seconds: u64,
    pub memory_bytes: u64,
    /// The PLM users whose browsers reached the room through the proxy, and
    /// how many seconds ago each last did, most recent first. The room's
    /// page asks its host every few seconds while it is open, so a member
    /// seen within [`MEMBER_RECENT`] has it open now.
    pub members: Vec<MemberSeen>,
    /// Nobody has used the room for its idle time, and a standing goal keeps
    /// it running: whose, and how far it has gone.
    pub kept_alive_by_goal: Option<GoalKeepAlive>,
}

/// One user's last request through the proxy to a room.
#[derive(Debug, Clone, Serialize, PartialEq, Eq)]
pub struct MemberSeen {
    pub username: String,
    pub seconds_ago: u64,
}

/// A member whose browser asked the room this recently has it open.
pub const MEMBER_RECENT: Duration = Duration::from_secs(90);

struct Hosted {
    upstream: Upstream,
    /// The room token: what the room proves itself with to the PLM store
    /// ([`crate::project_store`]). Held only here and in the room's run
    /// folder; it ends with the host.
    store_token: Option<String>,
    mcp_port: u16,
    run: PathBuf,
    child: Child,
    /// Held, never written: closing it ends the child.
    stdin: Option<ChildStdin>,
    started_at: Timestamp,
    /// The last request through the proxy, or the start.
    last_used: Instant,
    clients: usize,
    /// Each PLM user's last request through the proxy.
    members: HashMap<String, Instant>,
    /// The goal keeping the room alive past its idle time, as the room last
    /// answered ([`Manager::tick`]); `None` while people use it.
    kept_by_goal: Option<GoalKeepAlive>,
}

/// A standing goal keeping a room alive with nobody in it, as the room
/// reports it: whose brief set it, the goal, and its counters. A goal does
/// so only within its own limits; the room decides, the manager asks.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct GoalKeepAlive {
    /// The room name of the person whose brief set the goal.
    pub author: String,
    pub goal: String,
    pub turn: u32,
    pub max_turns: u32,
    pub used_secs: u64,
    pub time_limit_secs: u64,
}

/// Ask the room on `port` whether a goal keeps it alive (`GET
/// /goal-keep-alive` with its manager secret). No answer, or one that cannot
/// be read, is no: the room stops as an idle room does.
fn ask_goal_keep_alive(port: u16, manager: &str) -> Option<GoalKeepAlive> {
    let agent = ureq::AgentBuilder::new().timeout(Duration::from_secs(2)).redirects(0).build();
    let text = agent
        .get(&format!("http://127.0.0.1:{port}/goal-keep-alive"))
        .set("Authorization", &format!("Bearer {manager}"))
        .call()
        .ok()?
        .into_string()
        .ok()?;
    let answer: serde_json::Value = serde_json::from_str(&text).ok()?;
    serde_json::from_value(answer.get("keep_alive")?.clone()).ok()
}

#[derive(Default)]
struct Inner {
    hosted: HashMap<String, Hosted>,
    /// Projects whose start is in flight.
    starting: Vec<String>,
    /// The room token of a start in flight: the room fills its working copy
    /// from the store before the start is done.
    starting_tokens: HashMap<String, String>,
    /// A room being stopped keeps its store token and members until it has
    /// exited (it sends its last board change as its standard input closes),
    /// and a new start of its project waits for that.
    stopping: HashMap<String, (Option<String>, Vec<String>)>,
    /// Why a project's workspace last ended, newest last, bounded.
    ended: Vec<(String, String)>,
}

/// The server's hosted project workspaces.
#[derive(Default)]
pub struct Manager(Mutex<Inner>);

impl Manager {
    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.0.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// Whether PLM user `username` has reached `project`'s running room
    /// through the proxy: only such a member is someone the room may save
    /// for ([`crate::api::project_store`]).
    pub fn has_member(&self, project: &str, username: &str) -> bool {
        let inner = self.lock();
        inner.hosted.get(project).is_some_and(|h| h.members.contains_key(username))
            || inner.stopping.get(project).is_some_and(|(_, members)| members.iter().any(|m| m == username))
    }

    /// Whether `secret` is the room token of `project`'s running room.
    pub fn store_token_matches(&self, project: &str, secret: &str) -> bool {
        let inner = self.lock();
        let sent = crate::security::token_hash(secret);
        let matches = [
            inner.hosted.get(project).and_then(|h| h.store_token.as_deref()),
            inner.starting_tokens.get(project).map(String::as_str),
            inner.stopping.get(project).and_then(|(token, _)| token.as_deref()),
        ]
        .into_iter()
        .flatten()
        .any(|token| crate::security::same_secret(&crate::security::token_hash(token), &sent));
        matches
    }

    /// The running workspace of `project`, if any.
    pub fn upstream(&self, project: &str) -> Option<Upstream> {
        self.lock().hosted.get(project).map(|h| h.upstream.clone())
    }

    pub fn status(&self, project: &str) -> Option<Status> {
        let inner = self.lock();
        inner.hosted.get(project).map(|h| Status {
            started_at: h.started_at,
            clients: h.clients,
            idle_seconds: h.last_used.elapsed().as_secs(),
            memory_bytes: crate::cad_sessions::resident_bytes(h.child.id()),
            members: {
                let mut seen: Vec<MemberSeen> = h
                    .members
                    .iter()
                    .map(|(username, at)| MemberSeen { username: username.clone(), seconds_ago: at.elapsed().as_secs() })
                    .collect();
                seen.sort_by(|a, b| a.seconds_ago.cmp(&b.seconds_ago).then_with(|| a.username.cmp(&b.username)));
                seen
            },
            kept_alive_by_goal: h.kept_by_goal.clone(),
        })
    }

    /// The projects whose workspaces run now, sorted.
    pub fn running_projects(&self) -> Vec<String> {
        let mut ids: Vec<String> = self.lock().hosted.keys().cloned().collect();
        ids.sort();
        ids
    }

    /// Whether `project`'s start is in flight.
    pub fn is_starting(&self, project: &str) -> bool {
        self.lock().starting.iter().any(|p| p == project)
    }

    /// Why `project`'s workspace last ended, if it did while this server ran.
    pub fn ended(&self, project: &str) -> Option<String> {
        self.lock().ended.iter().rev().find(|(p, _)| p == project).map(|(_, why)| why.clone())
    }

    /// How many are running.
    pub fn running(&self) -> usize {
        self.lock().hosted.len()
    }

    /// A request from PLM user `username` went through the proxy: the
    /// workspace is in use.
    pub fn touch(&self, project: &str, username: &str) {
        if let Some(h) = self.lock().hosted.get_mut(project) {
            let now = Instant::now();
            h.last_used = now;
            h.members.insert(username.to_string(), now);
        }
    }

    /// A WebSocket opened (`true`) or closed through the proxy.
    pub fn connected(&self, project: &str, open: bool) {
        if let Some(h) = self.lock().hosted.get_mut(project) {
            if open {
                h.clients += 1;
            } else {
                h.clients = h.clients.saturating_sub(1);
            }
            h.last_used = Instant::now();
        }
    }

    /// Make sure `project`'s workspace runs: answers it and whether this call
    /// started it. Blocking (it waits for the child to listen, or for a start
    /// another member made a moment earlier), so an async caller runs it on a
    /// blocking thread. `prepare` runs before the child does (the PLM writes
    /// the project's linked records into the folder); its refusal refuses the
    /// start.
    pub fn ensure(
        &self,
        config: &Config,
        data: &Path,
        project: &str,
        public_url: &str,
        prepare: &dyn Fn(&Paths) -> Result<(), Error>,
    ) -> Result<(Upstream, bool), Error> {
        let mut paths = paths(data, project)?;
        if config.store_url.is_some() {
            // The PLM store: the room works in a copy under run/, gone at stop.
            paths.workspace = working_copy(&paths);
        }
        let deadline = Instant::now() + config.limits.start_timeout + Duration::from_secs(5);
        loop {
            {
                let mut inner = self.lock();
                if let Some(h) = inner.hosted.get(project) {
                    return Ok((h.upstream.clone(), false));
                }
                // A start waits for the project's previous room to finish
                // stopping: its run folder is removed and made again here.
                if !inner.starting.iter().any(|p| p == project) && !inner.stopping.contains_key(project) {
                    let all = inner.hosted.len() + inner.starting.len();
                    if all >= config.limits.total {
                        return Err(Error::too_many(format!(
                            "The server is already running {all} project workspaces, the most it allows at once. Try again when one closes, or ask an administrator."
                        )));
                    }
                    inner.starting.push(project.to_string());
                    break;
                }
            }
            // Another member is starting it, or its last room is stopping: wait.
            if Instant::now() >= deadline {
                return Err(Error::too_many("The project's workspace is still starting. Try again in a moment."));
            }
            std::thread::sleep(Duration::from_millis(100));
        }
        // What an earlier run left goes before the PLM writes its copies.
        let _ = std::fs::remove_dir_all(&paths.run);
        let launched = prepare(&paths).and_then(|()| self.launch(config, &paths, public_url));
        let mut inner = self.lock();
        inner.starting.retain(|p| p != project);
        inner.starting_tokens.remove(project);
        let hosted = launched?;
        let upstream = hosted.upstream.clone();
        inner.hosted.insert(project.to_string(), hosted);
        Ok((upstream, true))
    }

    /// A loopback port no hosted project's CAD holds, for `BREP_MCP_PORT`.
    fn free_mcp_port(&self) -> Result<u16, Error> {
        let taken: Vec<u16> = self.lock().hosted.values().map(|h| h.mcp_port).collect();
        for _ in 0..32 {
            let port = std::net::TcpListener::bind("127.0.0.1:0").and_then(|l| l.local_addr()).map_err(Error::internal)?.port();
            if !taken.contains(&port) {
                return Ok(port);
            }
        }
        Err(Error::internal("no free loopback port for the workspace's CAD"))
    }

    fn launch(&self, config: &Config, paths: &Paths, public_url: &str) -> Result<Hosted, Error> {
        if !config.executable.is_file() {
            return Err(Error::bad_request(format!(
                "The application this server hosts project workspaces with is missing ({}). Tell the server's administrator.",
                config.executable.display()
            )));
        }
        for dir in [
            paths.workspace.clone(),
            paths.home.join(".config"),
            paths.home.join(".local/share"),
            paths.home.join(".cache"),
            paths.run.join("tmp"),
        ] {
            std::fs::create_dir_all(&dir).map_err(Error::internal)?;
        }
        crate::cad_sessions::private_dir(&paths.root)?;
        crate::cad_sessions::private_dir(&paths.run)?;
        let codex = crate::agents::codex_home(&paths.codex_home, &config.pass_env, &|name| std::env::var_os(name));
        if !codex.from_operator {
            crate::agents::ensure_private(&codex.path).map_err(Error::internal)?;
        }
        let mcp_port = self.free_mcp_port()?;
        let store_token = match &config.store_url {
            Some(_) => {
                let secret = crate::security::new_token_secret();
                crate::cad_sessions::write_private(&paths.store_token, secret.as_bytes()).map_err(Error::internal)?;
                let project = paths.root.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                self.lock().starting_tokens.insert(project, secret.clone());
                Some(secret)
            }
            None => None,
        };
        let spec = launch_spec(config, paths, public_url, mcp_port, &|name| std::env::var_os(name));
        let log = std::fs::OpenOptions::new().create(true).write(true).truncate(true).open(&paths.log).map_err(Error::internal)?;
        let mut command = Command::new(&spec.program);
        command
            .args(&spec.args)
            .current_dir(&spec.current_dir)
            .env_clear()
            .envs(spec.env.iter().map(|(k, v)| (k, v)))
            .stdin(Stdio::piped())
            .stdout(log.try_clone().map_err(Error::internal)?)
            .stderr(log);
        crate::cad_sessions::child_setup(&mut command, config.limits.nice, None);
        let mut child = crate::cad_sessions::spawn_steady(command)
            .map_err(|error| Error::bad_request(format!("Could not start the project workspace: {error}")))?;
        let stdin = child.stdin.take();
        let deadline = Instant::now() + config.limits.start_timeout;
        let ready = loop {
            if let Some(info) = read_serve_info(&paths.serve_info) {
                break Ok(info);
            }
            if let Ok(Some(status)) = child.try_wait() {
                break Err(format!("the workspace host stopped as it started ({status})"));
            }
            if Instant::now() >= deadline {
                break Err(format!("the workspace host did not start within {} seconds", config.limits.start_timeout.as_secs()));
            }
            std::thread::sleep(Duration::from_millis(100));
        };
        let info = match ready {
            Ok(info) => info,
            Err(why) => {
                drop(stdin);
                let _ = child.kill();
                let _ = child.wait();
                let _ = std::fs::remove_dir_all(&paths.run);
                eprintln!("brep-plm: project workspace start failed: {why}{}", crate::cad_sessions::log_tail(&paths.log));
                return Err(Error::bad_request(format!("Could not start the project workspace: {why}.")));
            }
        };
        Ok(Hosted {
            upstream: Upstream { port: info.port, invite: info.invite, manager: info.manager, viewer: info.viewer },
            store_token,
            mcp_port,
            run: paths.run.clone(),
            child,
            stdin,
            started_at: crate::db::now(),
            last_used: Instant::now(),
            clients: 0,
            members: HashMap::new(),
            kept_by_goal: None,
        })
    }

    /// Stop `project`'s workspace; `false` when none ran.
    pub fn stop(&self, project: &str, reason: &str) -> bool {
        let hosted = {
            let mut inner = self.lock();
            let Some(hosted) = inner.hosted.remove(project) else { return false };
            remember(&mut inner, project, reason);
            keep_while_stopping(&mut inner, project, &hosted);
            hosted
        };
        self.end(project, hosted);
        true
    }

    /// Enforce the limits once; answers each project whose workspace ended
    /// and why.
    pub fn tick(&self, limits: &Limits) -> Vec<(String, String)> {
        let mut ending = Vec::new();
        let mut out = Vec::new();
        // Rooms nobody has used for the idle time: each is asked, without the
        // lock, whether a goal keeps it alive.
        let idle: Vec<(String, u16, String)> = {
            let mut inner = self.lock();
            let mut idle = Vec::new();
            for (id, h) in inner.hosted.iter_mut() {
                if h.clients == 0 && h.last_used.elapsed() > limits.idle {
                    idle.push((id.clone(), h.upstream.port, h.upstream.manager.clone()));
                } else {
                    h.kept_by_goal = None;
                }
            }
            idle
        };
        let kept: HashMap<String, Option<GoalKeepAlive>> =
            idle.into_iter().map(|(id, port, manager)| (id, ask_goal_keep_alive(port, &manager))).collect();
        {
            let mut inner = self.lock();
            let mut why: Vec<(String, String)> = Vec::new();
            for (id, h) in inner.hosted.iter_mut() {
                if let Ok(Some(status)) = h.child.try_wait() {
                    why.push((id.clone(), format!("The workspace host stopped ({status}).")));
                    continue;
                }
                let rss = crate::cad_sessions::resident_bytes(h.child.id());
                if rss > limits.memory_bytes {
                    why.push((id.clone(), format!(
                        "The workspace used {:.1} GB of memory, more than the {:.1} GB one may use, and was stopped.",
                        rss as f64 / (1u64 << 30) as f64,
                        limits.memory_bytes as f64 / (1u64 << 30) as f64
                    )));
                } else if h.clients == 0 && h.last_used.elapsed() > limits.idle {
                    // Asked above; a room that went idle since is asked next tick.
                    match kept.get(id) {
                        Some(Some(goal)) => h.kept_by_goal = Some(goal.clone()),
                        Some(None) => {
                            h.kept_by_goal = None;
                            why.push((id.clone(), format!("Nobody used the workspace for {} minutes, so it was stopped.", limits.idle.as_secs() / 60)));
                        }
                        None => {}
                    }
                }
            }
            for (id, reason) in why {
                if let Some(h) = inner.hosted.remove(&id) {
                    remember(&mut inner, &id, &reason);
                    keep_while_stopping(&mut inner, &id, &h);
                    ending.push((id.clone(), h));
                    out.push((id, reason));
                }
            }
        }
        ending.into_iter().for_each(|(id, h)| self.end(&id, h));
        out
    }

    /// Stop every workspace (server shutdown).
    pub fn stop_all(&self) {
        let all: Vec<(String, Hosted)> = {
            let mut inner = self.lock();
            let all: Vec<(String, Hosted)> = inner.hosted.drain().collect();
            for (id, h) in &all {
                keep_while_stopping(&mut inner, id, h);
            }
            all
        };
        all.into_iter().for_each(|(id, h)| self.end(&id, h));
    }

    /// End `hosted`, then forget the store token it kept while stopping.
    fn end(&self, project: &str, hosted: Hosted) {
        end(hosted);
        self.lock().stopping.remove(project);
    }

    /// Start-up: remove what an earlier run left in each project's `run/`.
    /// Its hosts ended with it (stdin closed, parent-death signal). The
    /// workspace folders and homes are the projects' own and stay.
    pub fn sweep(data: &Path) -> usize {
        let mut removed = 0;
        if let Ok(entries) = std::fs::read_dir(data.join(DIR)) {
            for entry in entries.flatten() {
                let run = entry.path().join("run");
                if run.is_dir() && std::fs::remove_dir_all(&run).is_ok() {
                    removed += 1;
                }
            }
        }
        removed
    }
}

fn keep_while_stopping(inner: &mut Inner, project: &str, hosted: &Hosted) {
    inner.stopping.insert(project.to_string(), (hosted.store_token.clone(), hosted.members.keys().cloned().collect()));
}

fn remember(inner: &mut Inner, project: &str, reason: &str) {
    inner.ended.push((project.to_string(), reason.to_string()));
    let excess = inner.ended.len().saturating_sub(64);
    inner.ended.drain(..excess);
}

/// End a host: close its stdin, give it a moment to save, kill it if it is
/// still there, remove its run files (never its folder or home).
fn end(mut hosted: Hosted) {
    drop(hosted.stdin.take());
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        match hosted.child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(50)),
            _ => {
                let _ = hosted.child.kill();
                let _ = hosted.child.wait();
                break;
            }
        }
    }
    let _ = std::fs::remove_dir_all(&hosted.run);
}

// ===========================================================================
// The PLM's copies in the workspace folder
// ===========================================================================

/// Where a copy's bytes come from.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Source {
    /// A revision's document, by store key.
    Document(String),
    /// An attachment or workspace file blob, by SHA-256.
    Blob(String),
}

/// What [`materialise`] writes under `PLM/`: files by their path relative to
/// `PLM/`, and the text of `PLM/Project links.md`.
#[derive(Debug, Clone, Default)]
pub struct Plan {
    pub files: Vec<(String, Source)>,
    pub index: String,
}

/// The folder in a workspace that is the PLM's.
pub const PLM_DIR: &str = "PLM";
/// The generated list of links.
pub const INDEX_FILE: &str = "Project links.md";
/// What the PLM wrote last time, so it removes only its own files.
pub const MANIFEST_FILE: &str = ".plm-copies.json";

/// One path segment safe on every file system the folder may be copied to.
fn clean_segment(raw: &str) -> String {
    let cleaned: String = raw
        .chars()
        .map(|c| if c.is_control() || matches!(c, '/' | '\\' | ':' | '*' | '?' | '"' | '<' | '>' | '|') { '_' } else { c })
        .collect();
    let cleaned = cleaned.trim().trim_matches('.').trim().to_string();
    let cleaned: String = cleaned.chars().take(150).collect();
    if cleaned.is_empty() { "_".into() } else { cleaned }
}

impl Plan {
    /// Add a copy at `relative` (segments split on `/`, each cleaned); a name
    /// taken already gets ` (2)`, ` (3)`… before its extension. The same
    /// source at the same name is one copy. Answers the path used.
    pub fn add(&mut self, relative: &str, source: Source) -> String {
        let segments: Vec<String> = relative.split('/').map(clean_segment).collect();
        let (dirs, file) = segments.split_at(segments.len() - 1);
        let file = &file[0];
        let (stem, ext) = match file.rfind('.') {
            Some(i) if i > 0 => (&file[..i], &file[i..]),
            _ => (file.as_str(), ""),
        };
        let mut n = 1;
        loop {
            let name = if n == 1 { file.clone() } else { format!("{stem} ({n}){ext}") };
            let path = dirs.iter().cloned().chain(std::iter::once(name)).collect::<Vec<_>>().join("/");
            match self.files.iter().find(|(p, _)| p.eq_ignore_ascii_case(&path)) {
                Some((_, s)) if *s == source => return path,
                Some(_) => n += 1,
                None => {
                    self.files.push((path.clone(), source));
                    return path;
                }
            }
        }
    }
}

/// Write `plan` into `workspace/PLM/`: each copy read-only, rewritten only
/// when its bytes changed, `Project links.md`, and the manifest. A copy the
/// last run wrote that the plan no longer has is removed; nothing the PLM did
/// not write is ever removed, in `PLM/` or anywhere else in the folder. A
/// copy whose source cannot be read (a document never written) is skipped
/// and named in the answer.
pub fn materialise(workspace: &Path, plan: &Plan, fetch: &dyn Fn(&Source) -> std::io::Result<Option<Vec<u8>>>) -> std::io::Result<Vec<String>> {
    let dir = workspace.join(PLM_DIR);
    std::fs::create_dir_all(&dir)?;
    let manifest = dir.join(MANIFEST_FILE);
    let before: Vec<String> = std::fs::read_to_string(&manifest).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default();
    let mut written: Vec<String> = Vec::new();
    let mut skipped = Vec::new();
    let mut put = |relative: &str, bytes: &[u8]| -> std::io::Result<()> {
        let path = dir.join(relative);
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)?;
        }
        if std::fs::read(&path).ok().as_deref() != Some(bytes) {
            // Read-only copies: remove, then write afresh.
            let _ = std::fs::remove_file(&path);
            std::fs::write(&path, bytes)?;
        }
        read_only(&path);
        written.push(relative.to_string());
        Ok(())
    };
    for (relative, source) in &plan.files {
        match fetch(source)? {
            Some(bytes) => put(relative, &bytes)?,
            None => skipped.push(relative.clone()),
        }
    }
    put(INDEX_FILE, plan.index.as_bytes())?;
    for old in before.iter().filter(|old| !written.contains(old)) {
        // Only paths this function wrote: relative, inside PLM/.
        if old.split('/').any(|s| s.is_empty() || s == "." || s == "..") {
            continue;
        }
        let _ = std::fs::remove_file(dir.join(old));
    }
    std::fs::write(&manifest, serde_json::to_string_pretty(&written).unwrap_or_default())?;
    Ok(skipped)
}

fn read_only(path: &Path) {
    if let Ok(meta) = std::fs::metadata(path) {
        let mut permissions = meta.permissions();
        permissions.set_readonly(true);
        let _ = std::fs::set_permissions(path, permissions);
    }
}

/// Materialise project `id`'s plan into its workspace folder, reading
/// documents and blobs from the store at `data`.
pub fn materialise_project(db: &crate::db::Db, id: &str) -> Result<Vec<String>, Error> {
    let mut paths = paths(db.root(), id)?;
    if db.security().config.project_workspaces.store_url.is_some() {
        paths.workspace = working_copy(&paths);
    }
    let plan = db.project_plan(id)?;
    let data = db.root().to_path_buf();
    let fetch = |source: &Source| -> std::io::Result<Option<Vec<u8>>> {
        match source {
            Source::Document(key) => db.read_document(key).map(|t| t.map(String::into_bytes)).map_err(|e| std::io::Error::other(e.message)),
            Source::Blob(sha) if crate::attach::is_sha256(sha) => match std::fs::read(crate::attach::blob_path(&data, sha)) {
                Ok(bytes) => Ok(Some(bytes)),
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(None),
                Err(error) => Err(error),
            },
            Source::Blob(_) => Ok(None),
        }
    };
    materialise(&paths.workspace, &plan, &fetch).map_err(|e| Error::internal(format!("writing the project's PLM copies: {e}")))
}
