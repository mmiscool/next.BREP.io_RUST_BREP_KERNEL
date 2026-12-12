//! The AI agents a project workspace runs, signed in once for the whole
//! server (owner 2026-12-09: "sign in once and use that for all the
//! projects", with no terminal, kept across restarts of the container).
//!
//! # One Codex home for every project
//!
//! A project workspace host has its own `HOME` ([`crate::project_workspaces`]),
//! but every one of them is given the same `CODEX_HOME`:
//! `<data>/agents/codex` ([`shared_codex_home`]), folder mode 0700. Codex keeps
//! its sign-in there, so one sign-in serves every project, and it lives in the
//! data folder, so it survives a restart or a redeploy of the container.
//!
//! An operator who already gives the server a `CODEX_HOME` and passes it on
//! with `--project-workspaces-pass-env CODEX_HOME` keeps it: that folder wins
//! ([`codex_home`]), for the workspaces and for the sign-in alike.
//!
//! # Signing in from the Settings page
//!
//! An administrator presses Sign in on the Settings page's AI agents card. The
//! server runs `codex login --device-auth` with that `CODEX_HOME`, reads the
//! verification address and the one-time code from its output
//! ([`parse_device_auth`]), and the page shows them: the address as a plain
//! link the person opens in their own browser, the code to type there. When
//! the command ends well the card says Signed in. One sign-in runs at a time;
//! Cancel and the time limit end it.
//!
//! # What never leaves
//!
//! The one-time code and the sign-in Codex stores are secrets.
//! - **Output:** the command's output is read into memory only, never into the
//!   server's log.
//! - **Who sees the code:** only the administrators' API returns it, while a
//!   sign-in waits for it.
//! - **Audit:** the log records who started a sign-in or sign-out and how it
//!   ended, in fixed words, never anything the command printed.
//! - **Backups:** the folder is in no backup, export or download the PLM
//!   makes, since [`crate::backup`] copies only what it lists. A restored
//!   server is signed in again from the page.
//! - **Permissions:** after a sign-in, every file under the folder is made
//!   0600 and every folder 0700 ([`tighten`]).

use std::ffi::OsString;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant, SystemTime};

use serde::Serialize;

use crate::model::{Actor, EntityRef, Timestamp};
use crate::Error;

/// The shared Codex home under `--data`.
pub const CODEX_DIR: &str = "agents/codex";

/// How long one sign-in may wait for the person: Codex's own code lasts
/// fifteen minutes.
pub const SIGN_IN_TIMEOUT: Duration = Duration::from_secs(15 * 60);

/// How long a sign-in may take to show its code before it is given up.
pub const CODE_TIMEOUT: Duration = Duration::from_secs(60);

/// How long `codex login status` and `codex --version` may take.
const QUICK_TIMEOUT: Duration = Duration::from_secs(15);

/// How long a status answer is reused (the page polls; a member's project
/// page asks too).
const STATUS_FRESH: Duration = Duration::from_secs(30);

/// The most output kept from one command.
const OUTPUT_CAP: usize = 64 * 1024;

/// `<data>/agents/codex`.
pub fn shared_codex_home(data: &Path) -> PathBuf {
    data.join(CODEX_DIR)
}

/// The Codex home the workspaces and the sign-in use.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CodexHome {
    pub path: PathBuf,
    /// The operator's own `CODEX_HOME` (named with
    /// `--project-workspaces-pass-env CODEX_HOME` and set), not the shared
    /// folder.
    pub from_operator: bool,
}

/// The operator's `CODEX_HOME` when they pass it on and it is set, else
/// `shared` (the server's own, [`shared_codex_home`]).
pub fn codex_home(shared: &Path, pass_env: &[String], env: &dyn Fn(&str) -> Option<OsString>) -> CodexHome {
    if pass_env.iter().any(|name| name == "CODEX_HOME") {
        if let Some(path) = env("CODEX_HOME").filter(|value| !value.is_empty()) {
            return CodexHome { path: PathBuf::from(path), from_operator: true };
        }
    }
    CodexHome { path: shared.to_path_buf(), from_operator: false }
}

/// Make `home` (and, for the shared one, `<data>/agents`) with mode 0700.
pub fn ensure_private(home: &Path) -> std::io::Result<()> {
    std::fs::create_dir_all(home)?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(home, std::fs::Permissions::from_mode(0o700))?;
        if let Some(parent) = home.parent().filter(|p| p.file_name().is_some_and(|n| n == "agents")) {
            std::fs::set_permissions(parent, std::fs::Permissions::from_mode(0o700))?;
        }
    }
    Ok(())
}

/// Every file under `home` 0600 and every folder 0700. Links are left alone.
pub fn tighten(home: &Path) {
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mut stack = vec![home.to_path_buf()];
        while let Some(dir) = stack.pop() {
            let _ = std::fs::set_permissions(&dir, std::fs::Permissions::from_mode(0o700));
            let Ok(entries) = std::fs::read_dir(&dir) else { continue };
            for entry in entries.flatten() {
                let Ok(kind) = entry.file_type() else { continue };
                if kind.is_dir() {
                    stack.push(entry.path());
                } else if kind.is_file() {
                    let _ = std::fs::set_permissions(entry.path(), std::fs::Permissions::from_mode(0o600));
                }
            }
        }
    }
    #[cfg(not(unix))]
    let _ = home;
}

// ===========================================================================
// Reading what Codex prints
// ===========================================================================

/// `text` without terminal colour codes (`ESC [ … letter`).
pub fn strip_ansi(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            if chars.peek() == Some(&'[') {
                chars.next();
                for next in chars.by_ref() {
                    if next.is_ascii_alphabetic() {
                        break;
                    }
                }
            }
            continue;
        }
        out.push(c);
    }
    out
}

/// What a person needs to finish a device sign-in.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct DeviceCode {
    /// Where to sign in: always `https://`.
    pub url: String,
    pub code: String,
}

/// The verification address and the one-time code from the output of
/// `codex login --device-auth`. It prints, among other lines:
///
/// ```text
/// 1. Open this link in your browser and sign in to your account
///    https://auth.openai.com/codex/device
///
/// 2. Enter this one-time code (expires in 15 minutes)
///    ABCD-EFGHI
/// ```
///
/// Read tolerantly: colour codes removed, the first `https://` address, and
/// the first code-shaped word after the line that names the one-time code.
/// `None` until both are there (the output arrives in pieces).
pub fn parse_device_auth(text: &str) -> Option<DeviceCode> {
    let plain = strip_ansi(text);
    let url = plain
        .split_whitespace()
        .find(|word| word.starts_with("https://") && word.len() > "https://".len())?
        .trim_end_matches(['.', ',', ')'])
        .to_string();
    let after = plain.find("one-time code").map(|at| &plain[at..])?;
    let code = after.lines().skip(1).flat_map(str::split_whitespace).find(|word| code_shaped(word))?.to_string();
    Some(DeviceCode { url, code })
}

/// Letters and digits in two or more groups joined by `-`, at most 32 long.
fn code_shaped(word: &str) -> bool {
    word.len() <= 32
        && word.contains('-')
        && word.split('-').all(|group| !group.is_empty() && group.chars().all(|c| c.is_ascii_alphanumeric()))
}

/// What `codex login status` says.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum Login {
    /// "Logged in using ChatGPT": `method` is what follows "using".
    SignedIn { method: String },
    SignedOut,
    /// Neither: the command failed or said something else. Never its output.
    Unknown,
}

/// Read `codex login status`'s output (both streams).
pub fn parse_status(text: &str) -> Login {
    let plain = strip_ansi(text);
    for line in plain.lines() {
        let line = line.trim();
        if let Some(method) = line.strip_prefix("Logged in using ") {
            return Login::SignedIn { method: method.trim().to_string() };
        }
        if line == "Not logged in" {
            return Login::SignedOut;
        }
    }
    Login::Unknown
}

// ===========================================================================
// Running Codex
// ===========================================================================

/// The `codex` this server runs: `configured` (`--codex-executable`) or the
/// first `codex` on `PATH`.
pub fn find_codex(configured: Option<&Path>, path_var: Option<OsString>) -> Option<PathBuf> {
    if let Some(path) = configured {
        return path.is_file().then(|| path.to_path_buf());
    }
    std::env::split_paths(&path_var?).map(|dir| dir.join("codex")).find(|candidate| candidate.is_file())
}

/// Read a child's two streams into one buffer, capped, on their own threads.
fn drain(child: &mut Child, into: &Arc<Mutex<String>>) -> Vec<std::thread::JoinHandle<()>> {
    let mut readers = Vec::new();
    let streams: Vec<Box<dyn Read + Send>> = [
        child.stdout.take().map(|s| Box::new(s) as Box<dyn Read + Send>),
        child.stderr.take().map(|s| Box::new(s) as Box<dyn Read + Send>),
    ]
    .into_iter()
    .flatten()
    .collect();
    for mut stream in streams {
        let into = into.clone();
        readers.push(std::thread::spawn(move || {
            let mut chunk = [0u8; 4096];
            loop {
                match stream.read(&mut chunk) {
                    Ok(0) | Err(_) => break,
                    Ok(n) => {
                        let mut text = into.lock().unwrap_or_else(|p| p.into_inner());
                        if text.len() < OUTPUT_CAP {
                            text.push_str(&String::from_utf8_lossy(&chunk[..n]));
                        }
                    }
                }
            }
        }));
    }
    readers
}

/// A codex command with `CODEX_HOME` set and its output piped to us, never
/// to the server's own streams.
fn codex_command(codex: &Path, home: &Path, args: &[&str]) -> Command {
    let mut command = Command::new(codex);
    command.args(args).env("CODEX_HOME", home).stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
    command
}

/// Run a short codex command: `(exited 0, output)`, or `None` when it could
/// not start or took longer than `wait` (then it is killed).
fn run_quick(codex: &Path, home: &Path, args: &[&str], wait: Duration) -> Option<(bool, String)> {
    let mut child = codex_command(codex, home, args).spawn().ok()?;
    let output = Arc::new(Mutex::new(String::new()));
    let readers = drain(&mut child, &output);
    let deadline = Instant::now() + wait;
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break Some(status),
            Ok(None) if Instant::now() < deadline => std::thread::sleep(Duration::from_millis(25)),
            _ => {
                let _ = child.kill();
                let _ = child.wait();
                break None;
            }
        }
    };
    for reader in readers {
        let _ = reader.join();
    }
    let text = output.lock().unwrap_or_else(|p| p.into_inner()).clone();
    status.map(|status| (status.success(), text))
}

/// How the server runs Codex: from the command line.
#[derive(Debug, Clone, Default)]
pub struct Config {
    /// `--codex-executable`; `None`: the first `codex` on `PATH`.
    pub executable: Option<PathBuf>,
    /// How long a sign-in may wait; `None`: [`SIGN_IN_TIMEOUT`].
    pub sign_in_timeout: Option<Duration>,
    /// How long a sign-in may take to show its code; `None`: [`CODE_TIMEOUT`].
    pub code_timeout: Option<Duration>,
}

/// Where a sign-in is.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    /// Started; Codex has not shown its code yet.
    Starting,
    /// The person signs in with this address and code.
    Waiting,
    SignedIn,
    Failed,
    Cancelled,
    TimedOut,
}

impl Phase {
    fn running(&self) -> bool {
        matches!(self, Phase::Starting | Phase::Waiting)
    }

    /// The words the audit log and the page use for an ending.
    fn words(&self) -> &'static str {
        match self {
            Phase::Starting | Phase::Waiting => "started",
            Phase::SignedIn => "signed in",
            Phase::Failed => "failed",
            Phase::Cancelled => "cancelled",
            Phase::TimedOut => "timed out",
        }
    }
}

/// The current or last sign-in, as the administrators' API shows it.
#[derive(Debug, Clone, Serialize)]
pub struct SignIn {
    pub phase: Phase,
    pub started_by: String,
    pub started_at: Timestamp,
    /// When the server gives up waiting (seconds since the epoch).
    pub ends_at: Timestamp,
    /// While [`Phase::Waiting`] only.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub device: Option<DeviceCode>,
    /// Why it failed, in the server's own words (never Codex's output).
    #[serde(skip_serializing_if = "String::is_empty")]
    pub message: String,
}

struct Attempt {
    view: SignIn,
    cancel: Arc<AtomicBool>,
}

#[derive(Default)]
struct Inner {
    attempt: Option<Attempt>,
    /// The last `codex login status` answer, by home.
    login: Option<(Instant, PathBuf, Login)>,
    /// `codex --version`, by executable.
    version: Option<(PathBuf, String)>,
}

/// The server's Codex sign-in: at most one at a time.
#[derive(Default)]
pub struct Manager(Arc<Mutex<Inner>>);

/// Codex on this server, for the AI agents card.
#[derive(Debug, Clone, Serialize)]
pub struct Status {
    pub installed: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
    #[serde(skip_serializing_if = "String::is_empty")]
    pub version: String,
    pub login: Login,
    /// When the stored sign-in was written (seconds since the epoch).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub signed_in_since: Option<Timestamp>,
    /// The operator's own `CODEX_HOME` is used, not the shared folder.
    pub home_from_operator: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sign_in: Option<SignIn>,
}

fn epoch(time: SystemTime) -> Timestamp {
    time.duration_since(SystemTime::UNIX_EPOCH).map(|d| d.as_secs() as Timestamp).unwrap_or(0)
}

impl Manager {
    fn lock(&self) -> std::sync::MutexGuard<'_, Inner> {
        self.0.lock().unwrap_or_else(|p| p.into_inner())
    }

    /// Whether a sign-in is running now.
    pub fn signing_in(&self) -> bool {
        self.lock().attempt.as_ref().is_some_and(|a| a.view.phase.running())
    }

    /// The sign-in state of `home`, at most `STATUS_FRESH` old. Blocking:
    /// may run `codex login status`.
    pub fn login(&self, codex: Option<&Path>, home: &Path) -> Login {
        if let Some((at, cached_home, login)) = &self.lock().login {
            if cached_home == home && at.elapsed() < STATUS_FRESH {
                return login.clone();
            }
        }
        let Some(codex) = codex else { return Login::Unknown };
        let login = match run_quick(codex, home, &["login", "status"], QUICK_TIMEOUT) {
            Some((_, text)) => parse_status(&text),
            None => Login::Unknown,
        };
        self.lock().login = Some((Instant::now(), home.to_path_buf(), login.clone()));
        login
    }

    fn forget_login(&self) {
        self.lock().login = None;
    }

    fn version(&self, codex: &Path, home: &Path) -> String {
        if let Some((path, version)) = &self.lock().version {
            if path == codex {
                return version.clone();
            }
        }
        let version = run_quick(codex, home, &["--version"], QUICK_TIMEOUT)
            .filter(|(ok, _)| *ok)
            .map(|(_, text)| {
                // `codex-cli 0.174.0`; a warning Codex prints on the other
                // stream is not the version.
                let plain = strip_ansi(&text);
                plain.lines().map(str::trim).find(|l| l.starts_with("codex")).unwrap_or("").to_string()
            })
            .unwrap_or_default();
        self.lock().version = Some((codex.to_path_buf(), version.clone()));
        version
    }

    /// Everything the card shows. Blocking.
    pub fn status(&self, codex: Option<&Path>, home: &CodexHome) -> Status {
        let login = self.login(codex, &home.path);
        let signed_in_since = matches!(login, Login::SignedIn { .. })
            .then(|| std::fs::metadata(home.path.join("auth.json")).and_then(|m| m.modified()).ok().map(epoch))
            .flatten();
        Status {
            installed: codex.is_some(),
            path: codex.map(|p| p.display().to_string()),
            version: codex.map(|c| self.version(c, &home.path)).unwrap_or_default(),
            login,
            signed_in_since,
            home_from_operator: home.from_operator,
            sign_in: self.lock().attempt.as_ref().map(|a| a.view.clone()),
        }
    }

    /// Start `codex login --device-auth`. `record` is called once when it
    /// ends, with the ending's words, from the thread that watches it.
    pub fn start(
        &self,
        codex: &Path,
        home: &Path,
        config: &Config,
        actor: &Actor,
        record: Box<dyn Fn(&'static str) + Send>,
    ) -> Result<SignIn, Error> {
        let mut inner = self.lock();
        if inner.attempt.as_ref().is_some_and(|a| a.view.phase.running()) {
            return Err(Error::conflict("A Codex sign-in is already running. Finish or cancel it first."));
        }
        ensure_private(home).map_err(|error| Error::internal(format!("Could not make the Codex folder: {error}")))?;
        let mut command = codex_command(codex, home, &["login", "--device-auth"]);
        crate::cad_sessions::child_setup(&mut command, 0, None);
        let mut child = crate::cad_sessions::spawn_steady(command)
            .map_err(|error| Error::bad_request(format!("Could not start Codex: {error}")))?;
        let output = Arc::new(Mutex::new(String::new()));
        let readers = drain(&mut child, &output);
        let timeout = config.sign_in_timeout.unwrap_or(SIGN_IN_TIMEOUT);
        let code_timeout = config.code_timeout.unwrap_or(CODE_TIMEOUT);
        let now = crate::db::now();
        let view = SignIn {
            phase: Phase::Starting,
            started_by: actor.username.clone(),
            started_at: now,
            ends_at: now + timeout.as_secs() as Timestamp,
            device: None,
            message: String::new(),
        };
        let cancel = Arc::new(AtomicBool::new(false));
        inner.attempt = Some(Attempt { view: view.clone(), cancel: cancel.clone() });
        inner.login = None;
        drop(inner);

        let shared = self.0.clone();
        let home = home.to_path_buf();
        std::thread::spawn(move || {
            let started = Instant::now();
            let set = |phase: Phase, device: Option<DeviceCode>, message: &str| {
                let mut inner = shared.lock().unwrap_or_else(|p| p.into_inner());
                if let Some(attempt) = inner.attempt.as_mut() {
                    attempt.view.phase = phase;
                    attempt.view.device = device;
                    attempt.view.message = message.to_string();
                }
            };
            let ending = loop {
                if cancel.load(Ordering::SeqCst) {
                    break (Phase::Cancelled, "");
                }
                let waiting = {
                    let inner = shared.lock().unwrap_or_else(|p| p.into_inner());
                    inner.attempt.as_ref().is_some_and(|a| a.view.phase == Phase::Waiting)
                };
                if !waiting {
                    let text = output.lock().unwrap_or_else(|p| p.into_inner()).clone();
                    if let Some(device) = parse_device_auth(&text).filter(|d| d.url.starts_with("https://")) {
                        set(Phase::Waiting, Some(device), "");
                    } else if started.elapsed() >= code_timeout {
                        break (Phase::Failed, "Codex did not show a sign-in code.");
                    }
                }
                match child.try_wait() {
                    Ok(Some(status)) if status.success() => break (Phase::SignedIn, ""),
                    Ok(Some(_)) => break (Phase::Failed, "Codex stopped without signing in. Try again; if it keeps failing, check the server can reach OpenAI."),
                    Ok(None) => {}
                    Err(_) => break (Phase::Failed, "Codex could not be watched."),
                }
                if started.elapsed() >= timeout {
                    break (Phase::TimedOut, "");
                }
                std::thread::sleep(Duration::from_millis(100));
            };
            if child.try_wait().ok().flatten().is_none() {
                let _ = child.kill();
            }
            let _ = child.wait();
            for reader in readers {
                let _ = reader.join();
            }
            // The output held the code: gone with this thread.
            output.lock().unwrap_or_else(|p| p.into_inner()).clear();
            if ending.0 == Phase::SignedIn {
                tighten(&home);
            }
            let words = ending.0.words();
            set(ending.0, None, ending.1);
            shared.lock().unwrap_or_else(|p| p.into_inner()).login = None;
            record(words);
        });
        Ok(view)
    }

    /// Cancel the running sign-in. `false`: none was running.
    pub fn cancel(&self) -> bool {
        let inner = self.lock();
        match inner.attempt.as_ref() {
            Some(attempt) if attempt.view.phase.running() => {
                attempt.cancel.store(true, Ordering::SeqCst);
                true
            }
            _ => false,
        }
    }

    /// Wait (a test, or the cancel route) until no sign-in runs, at most `wait`.
    pub fn settle(&self, wait: Duration) -> bool {
        let deadline = Instant::now() + wait;
        while self.signing_in() {
            if Instant::now() >= deadline {
                return false;
            }
            std::thread::sleep(Duration::from_millis(20));
        }
        true
    }

    /// `codex logout`. Blocking.
    pub fn sign_out(&self, codex: &Path, home: &Path) -> Result<(), Error> {
        if self.signing_in() {
            return Err(Error::conflict("A Codex sign-in is running. Cancel it first."));
        }
        let result = run_quick(codex, home, &["logout"], QUICK_TIMEOUT);
        self.forget_login();
        match result {
            Some((true, _)) => Ok(()),
            _ => Err(Error::bad_request("Codex could not sign out.")),
        }
    }
}

/// The audit entity for the agents' sign-in.
pub fn entity() -> EntityRef {
    EntityRef { kind: "settings".into(), id: "agents.codex".into(), label: "AI agents: Codex".into(), part_id: String::new() }
}

