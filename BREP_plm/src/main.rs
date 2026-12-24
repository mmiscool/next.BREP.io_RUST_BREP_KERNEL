//! `brep-plm` — serve the PLM.
//!
//! ```text
//! brep-plm serve [--data <dir>] [--bind <addr>] [--scripts <dir>]
//!                [--secure-cookies off|on|auto] [--trust-proxy]
//!                [--tls-cert <pem> --tls-key <pem>] [--lock-script-editor]
//!                [--max-attachment-mb <n>] [--max-document-mb <n>]
//!                [--min-client-version <v>]
//!                [--backup-dir <dir> [--backup-every <minutes>] [--backup-keep <n>]]
//!                [--web-dir <dir>]
//!                [--bake-worker-executable <file> --bake-worker-token-file <file>
//!                 --bake-worker-url <url>]
//!                [--cad-app <dir>] [--cad-connect-src <origin>]...
//!                [--cad-sessions-executable <brep-app> [--cad-sessions-url <url>]
//!                 [--cad-sessions-total <n>]
//!                 [--cad-sessions-idle-minutes <n>] [--cad-sessions-max-hours <n>]
//!                 [--cad-sessions-memory-mb <n>] [--cad-sessions-nice <n>]
//!                 [--cad-sessions-unsandboxed]]
//!                [--project-workspaces | --no-project-workspaces]
//!                [--project-workspaces-executable <brep-app>]
//!                [--project-workspaces-public-url <origin>]
//!                [--project-workspaces-pass-env <NAME>]...
//!                [--project-workspaces-plm-store]
//!                [--project-workspaces-total <n>] [--project-workspaces-idle-minutes <n>]
//!                [--project-workspaces-memory-mb <n>] [--project-workspaces-nice <n>]
//!                [--codex-executable <codex>]
//! brep-plm backup  [--data <dir>] [--scripts <dir>] --out <file.tar.gz>
//! brep-plm restore --from <file.tar.gz> --data <new dir>
//! brep-plm export  [--data <dir>] --out <file> [--format json|parts-csv|structure-csv]
//! ```
//!
//! The hardening flags are described in `brep_plm::security` and GUIDE.md.
//!
//! The data directory holds `plm.sqlite` (the metadata and the audit log) and
//! a `models/` tree; both are created on first run. The first run also seeds one
//! administrator and prints its generated password ONCE. No build of this
//! server ships a known password, which is why it cannot be recovered — make
//! another admin before you lose it.
//!
//! `--scripts` names the administrator's scripts directory (default
//! `<data>/scripts`), typically a git checkout. See `brep_plm::scripting`.
//!
//! `--cad-app` names the directory the wasm CAD app is served from (default
//! `<data>/cad-app`), at `/cad/app/web/index.html`. See `brep_plm::cad`.

use std::sync::Arc;

use brep_plm::api;
use brep_plm::db::Db;
use brep_plm::security::{CookieSecurity, ServerConfig};

#[cfg(not(target_family = "wasm"))]
#[global_allocator]
static NATIVE_ALLOCATOR: rusty_alloc_api::RustyAlloc = rusty_alloc_api::RustyAlloc;

const DEFAULT_BIND: &str = "127.0.0.1:8088";
const DEFAULT_DATA: &str = "./plm-data";

fn usage() -> ! {
    use brep_plm::version::MIN_CLIENT_VERSION as MIN_CLIENT;
    eprintln!(
        "brep-plm — the BREP PLM server\n\
         \n\
         USAGE:\n    \
             brep-plm serve [OPTIONS]\n    \
             brep-plm backup  [--data <dir>] [--scripts <dir>] --out <file.tar.gz>\n    \
             brep-plm restore --from <file.tar.gz> --data <new dir>\n    \
             brep-plm export  [--data <dir>] --out <file> [--format json|parts-csv|structure-csv]\n\
         \n\
         OPTIONS:\n    \
             --data <dir>             where plm.sqlite and models/ live [default: {DEFAULT_DATA}]\n    \
             --bind <addr>            the listen address              [default: {DEFAULT_BIND}]\n    \
             --scripts <dir>          the admin's hook scripts        [default: <data>/scripts]\n    \
             --secure-cookies <mode>  off | on | auto                 [default: off; on with --tls-cert]\n    \
             --trust-proxy            believe X-Forwarded-For / -Proto from a reverse proxy\n    \
             --tls-cert <pem>         serve HTTPS with this certificate chain\n    \
             --tls-key <pem>          ... and this private key\n    \
             --lock-script-editor     turn the in-browser script editor off, whatever Settings say\n    \
             --max-attachment-mb <n>  the largest attachment upload       [default: 100]\n    \
             --max-document-mb <n>    the largest document or recovery write [default: 64]\n    \
             --min-client-version <v> refuse CAD apps older than v (raise only) [default: {MIN_CLIENT}]\n    \
             --backup-dir <dir>       where \"Back up now\" and scheduled backups are saved\n    \
             --backup-every <min>     take a backup every <min> minutes    [needs --backup-dir]\n    \
             --backup-keep <n>        how many saved backups to keep       [default: 7]\n    \
             --web-dir <dir>          live frontend overrides (missing files use embedded assets)\n    \
             --bake-worker-executable <file>  native brep-app for admin Start/Stop\n    \
             --bake-worker-token-file <file>  worker API token file (never the token itself)\n    \
             --bake-worker-url <url>   address the worker uses to reach this server\n    \
             --bake-worker-start       start the bake worker with the server (needs the three above)\n    \
             --cad-app <dir>          the hosted CAD app's web/ and pkg/   [default: <data>/cad-app]\n    \
             --cad-connect-src <url>  an origin the hosted app may call (repeatable)\n    \
             --cad-sessions-executable <file>  turn on CAD sessions run on this server, with this brep-app\n    \
             --cad-sessions-url <url>  the address a session reaches this server at [default: http://<bind>]\n    \
             --cad-sessions-total <n>         sessions at once, all users    [default: 8]\n    \
             --cad-sessions-idle-minutes <n>  close a session no browser shows [default: 30]\n    \
             --cad-sessions-max-hours <n>     close a session this old       [default: 12]\n    \
             --cad-sessions-memory-mb <n>     close a session using more     [default: 4096]\n    \
             --cad-sessions-nice <n>          a session's nice level, 0-19   [default: 10]\n    \
             --cad-sessions-unsandboxed       run sessions without the sandbox (Landlock and seccomp)\n    \
             --project-workspaces             host each project's canvas workspace on this server, whatever\n    \
                                              the Settings page says (brep-app --workspace; NOT sandboxed:\n    \
                                              its agents need the network). Without it an administrator\n    \
                                              turns them on there, when the server has the executable\n    \
             --no-project-workspaces          never host them, whatever the Settings page says\n    \
             --project-workspaces-executable <file>  the brep-app that hosts them [default: --cad-sessions-executable]\n    \
             --project-workspaces-public-url <origin> the origin browsers reach this server at [default: each request's]\n    \
             --project-workspaces-pass-env <NAME>    also pass this variable to the host (repeatable; e.g. an agent's API key;\n    \
                                              CODEX_HOME here keeps your own Codex home instead of <data>/agents/codex)\n    \
             --project-workspaces-plm-store          a hosted room keeps its work in the PLM: models as parts, notes and\n    \
                                                     images as files in the project's PLM folder (off: in its folder on disk)\n    \
             --project-workspaces-total <n>          workspaces at once, all projects [default: 8]\n    \
             --project-workspaces-idle-minutes <n>   stop a workspace nobody uses     [default: 60]\n    \
             --project-workspaces-memory-mb <n>      stop a host using more           [default: 8192]\n    \
             --project-workspaces-nice <n>           a host's nice level, 0-19        [default: 10]\n    \
                                              (any of these four: the limits are the command line's,\n    \
                                              and the Settings page shows them read-only)\n    \
             --codex-executable <file>        the codex an administrator signs in from Settings, AI agents\n    \
                                              [default: the first codex on PATH]\n"
    );
    std::process::exit(2)
}

#[tokio::main]
async fn main() {
    let mut args = std::env::args().skip(1);
    let command = args.next().unwrap_or_else(|| "serve".into());
    if command == "-h" || command == "--help" {
        usage();
    }
    if command == "backup" {
        backup(args);
    }
    if command == "restore" {
        restore(args);
    }
    if command == "export" {
        export(args);
    }
    if command != "serve" {
        eprintln!("brep-plm: unknown command '{command}'");
        usage();
    }

    let mut bind = DEFAULT_BIND.to_string();
    let mut data = DEFAULT_DATA.to_string();
    let mut scripts: Option<std::path::PathBuf> = None;
    let mut config = ServerConfig::default();
    let mut worker_executable: Option<std::path::PathBuf> = None;
    let mut worker_token: Option<std::path::PathBuf> = None;
    let mut worker_url: Option<String> = None;
    let mut worker_start = false;
    let mut secure_cookies: Option<CookieSecurity> = None;
    let mut tls_cert: Option<std::path::PathBuf> = None;
    let mut tls_key: Option<std::path::PathBuf> = None;
    let mut session_executable: Option<std::path::PathBuf> = None;
    let mut session_url: Option<String> = None;
    let mut session_sandbox = true;
    let mut session_limits = brep_plm::cad_sessions::Limits::default();
    let mut projects_on = false;
    let mut projects_off = false;
    let mut projects_executable: Option<std::path::PathBuf> = None;
    let mut projects_public: Option<String> = None;
    let mut projects_pass_env: Vec<String> = Vec::new();
    let mut projects_limits = brep_plm::project_workspaces::Limits::default();
    let mut projects_tuned = false;
    let mut projects_store = false;
    let number = |flag: &str, text: Option<String>| -> u64 {
        let text = text.unwrap_or_else(|| usage());
        text.parse().ok().filter(|n| *n > 0).unwrap_or_else(|| {
            eprintln!("brep-plm: {flag} takes a whole number above 0, not '{text}'");
            usage()
        })
    };
    while let Some(flag) = args.next() {
        match flag.as_str() {
            "--bind" => bind = args.next().unwrap_or_else(|| usage()),
            "--data" => data = args.next().unwrap_or_else(|| usage()),
            "--scripts" => scripts = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--secure-cookies" => {
                let mode = args.next().unwrap_or_else(|| usage());
                secure_cookies = Some(mode.parse().unwrap_or_else(|e| {
                    eprintln!("brep-plm: --secure-cookies: {e}");
                    usage()
                }));
            }
            "--trust-proxy" => config.trust_proxy = true,
            "--tls-cert" => tls_cert = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--tls-key" => tls_key = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--lock-script-editor" => config.lock_script_editor = true,
            "--backup-dir" => config.backup_dir = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--backup-every" => {
                let text = args.next().unwrap_or_else(|| usage());
                config.backup_every_minutes = text.parse().ok().filter(|n| *n > 0).unwrap_or_else(|| {
                    eprintln!("brep-plm: --backup-every takes a whole number of minutes above 0, not '{text}'");
                    usage()
                });
            }
            "--backup-keep" => {
                let text = args.next().unwrap_or_else(|| usage());
                config.backup_keep = text.parse().ok().filter(|n| *n > 0).unwrap_or_else(|| {
                    eprintln!("brep-plm: --backup-keep takes a whole number above 0, not '{text}'");
                    usage()
                });
            }
            "--web-dir" => config.web_dir = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--bake-worker-executable" => worker_executable = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--bake-worker-token-file" => worker_token = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--bake-worker-url" => worker_url = Some(args.next().unwrap_or_else(|| usage())),
            "--bake-worker-start" => worker_start = true,
            "--cad-sessions-executable" => session_executable = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--cad-sessions-url" => session_url = Some(args.next().unwrap_or_else(|| usage())),
            "--cad-sessions-total" => session_limits.total = number(&flag, args.next()) as usize,
            "--cad-sessions-idle-minutes" => session_limits.idle = std::time::Duration::from_secs(number(&flag, args.next()) * 60),
            "--cad-sessions-max-hours" => session_limits.max_life = std::time::Duration::from_secs(number(&flag, args.next()) * 3600),
            "--cad-sessions-memory-mb" => session_limits.memory_bytes = number(&flag, args.next()) << 20,
            "--cad-sessions-nice" => {
                let text = args.next().unwrap_or_else(|| usage());
                session_limits.nice = text.parse().ok().filter(|n| (0..=19).contains(n)).unwrap_or_else(|| {
                    eprintln!("brep-plm: --cad-sessions-nice takes a whole number from 0 to 19, not '{text}'");
                    usage()
                });
            }
            "--cad-sessions-unsandboxed" => session_sandbox = false,
            "--codex-executable" => config.codex.executable = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--project-workspaces" => projects_on = true,
            "--no-project-workspaces" => projects_off = true,
            "--project-workspaces-plm-store" => projects_store = true,
            "--project-workspaces-executable" => projects_executable = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--project-workspaces-public-url" => {
                let origin = args.next().unwrap_or_else(|| usage());
                if !(origin.starts_with("http://") || origin.starts_with("https://")) || origin.trim_end_matches('/').matches('/').count() > 2 {
                    eprintln!("brep-plm: --project-workspaces-public-url takes an origin such as https://plm.example, not '{origin}'");
                    usage();
                }
                projects_public = Some(origin.trim_end_matches('/').to_string());
            }
            "--project-workspaces-pass-env" => {
                let name = args.next().unwrap_or_else(|| usage());
                if name.is_empty() || !name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
                    eprintln!("brep-plm: --project-workspaces-pass-env takes a variable name, not '{name}'");
                    usage();
                }
                projects_pass_env.push(name);
            }
            "--project-workspaces-total" => {
                projects_tuned = true;
                projects_limits.total = number(&flag, args.next()) as usize;
            }
            "--project-workspaces-idle-minutes" => {
                projects_tuned = true;
                projects_limits.idle = std::time::Duration::from_secs(number(&flag, args.next()) * 60);
            }
            "--project-workspaces-memory-mb" => {
                projects_tuned = true;
                projects_limits.memory_bytes = number(&flag, args.next()) << 20;
            }
            "--project-workspaces-nice" => {
                projects_tuned = true;
                let text = args.next().unwrap_or_else(|| usage());
                projects_limits.nice = text.parse().ok().filter(|n| (0..=19).contains(n)).unwrap_or_else(|| {
                    eprintln!("brep-plm: --project-workspaces-nice takes a whole number from 0 to 19, not '{text}'");
                    usage()
                });
            }
            "--cad-app" => config.cad_app_dir = Some(args.next().unwrap_or_else(|| usage()).into()),
            "--cad-connect-src" => {
                let origin = args.next().unwrap_or_else(|| usage());
                if let Err(error) = brep_plm::cad::check_connect_origin(&origin) {
                    eprintln!("brep-plm: --cad-connect-src: {error}");
                    usage();
                }
                config.cad_connect_src.push(origin);
            }
            "--max-attachment-mb" => {
                let text = args.next().unwrap_or_else(|| usage());
                let mb: u64 = text.parse().ok().filter(|n| *n > 0).unwrap_or_else(|| {
                    eprintln!("brep-plm: --max-attachment-mb takes a whole number of megabytes above 0, not '{text}'");
                    usage()
                });
                config.max_attachment_bytes = mb.saturating_mul(1024 * 1024);
            }
            "--max-document-mb" => {
                let text = args.next().unwrap_or_else(|| usage());
                let mb: u64 = text.parse().ok().filter(|n| *n > 0).unwrap_or_else(|| {
                    eprintln!("brep-plm: --max-document-mb takes a whole number of megabytes above 0, not '{text}'");
                    usage()
                });
                config.max_document_bytes = mb.saturating_mul(1024 * 1024);
            }
            "--min-client-version" => {
                let text = args.next().unwrap_or_else(|| usage());
                if let Err(error) = brep_plm::version::check_floor(&text) {
                    eprintln!("brep-plm: --min-client-version: {error}");
                    std::process::exit(2);
                }
                config.min_client_version = Some(text);
            }
            other => {
                eprintln!("brep-plm: unknown option '{other}'");
                usage();
            }
        }
    }
    if config.backup_every_minutes > 0 && config.backup_dir.is_none() {
        eprintln!("brep-plm: --backup-every needs --backup-dir");
        usage();
    }
    if let Some(dir) = &config.backup_dir {
        if let Err(error) = std::fs::create_dir_all(dir) {
            eprintln!("brep-plm: --backup-dir {}: {error}", dir.display());
            std::process::exit(1);
        }
    }
    let tls = match (&tls_cert, &tls_key) {
        (Some(cert), Some(key)) => match brep_plm::tls::load(cert, key) {
            Ok(tls) => Some(tls),
            Err(error) => {
                eprintln!("brep-plm: TLS: {error}");
                std::process::exit(1);
            }
        },
        (None, None) => None,
        _ => {
            eprintln!("brep-plm: --tls-cert and --tls-key go together");
            usage();
        }
    };
    config.tls = tls.is_some();
    // Serving HTTPS itself, the server knows every request is secure.
    config.secure_cookies = secure_cookies.unwrap_or(if config.tls { CookieSecurity::On } else { CookieSecurity::Off });

    if let Some(dir) = config.web_dir.take() {
        match dir.canonicalize() {
            Ok(path) if path.is_dir() => config.web_dir = Some(path),
            _ => {
                eprintln!("brep-plm: --web-dir must name an existing directory: {}", dir.display());
                std::process::exit(1);
            }
        }
    }

    if worker_executable.is_some() || worker_token.is_some() || worker_url.is_some() {
        let (Some(executable), Some(token_file), Some(server_url)) = (worker_executable, worker_token, worker_url) else {
            eprintln!("brep-plm: configure all three --bake-worker-executable, --bake-worker-token-file and --bake-worker-url options");
            usage();
        };
        config.bake_worker = Some(brep_plm::bake_worker::Config { executable, token_file, server_url });
    } else if worker_start {
        eprintln!("brep-plm: --bake-worker-start needs --bake-worker-executable, --bake-worker-token-file and --bake-worker-url");
        usage();
    }
    // Bound before the CAD session settings: a session reaches this server
    // at the port actually bound, which --bind 127.0.0.1:0 learns only here.
    let listener = match tokio::net::TcpListener::bind(&bind).await {
        Ok(listener) => listener,
        Err(error) => {
            eprintln!("brep-plm: cannot bind {bind}: {error}");
            std::process::exit(1);
        }
    };
    // Project workspaces: the executable is their own or the CAD sessions'.
    // With it, an administrator may turn them on (Settings), unless the
    // command line forces them on or forbids them; limits given here replace
    // the page's.
    {
        use brep_plm::project_workspaces::{Host, Mode};
        if projects_on && projects_off {
            eprintln!("brep-plm: --project-workspaces and --no-project-workspaces contradict each other");
            usage();
        }
        let executable = projects_executable.clone().or_else(|| session_executable.clone());
        if projects_on && executable.is_none() {
            eprintln!("brep-plm: --project-workspaces needs --project-workspaces-executable or --cad-sessions-executable");
            usage();
        }
        let executable = executable.map(|e| std::fs::canonicalize(&e).unwrap_or(e));
        let hosts_rooms = executable
            .as_deref()
            .is_some_and(|e| !projects_off && brep_plm::project_workspaces::hosts_rooms(e, std::time::Duration::from_secs(10)));
        config.project_workspaces = Host {
            mode: if projects_on { Mode::Forced } else if projects_off { Mode::Forbidden } else { Mode::Setting },
            executable,
            public_origin: projects_public.clone(),
            pass_env: projects_pass_env.clone(),
            limits: projects_tuned.then(|| projects_limits.clone()),
            hosts_rooms,
            // The room reaches this server on loopback, as a CAD session does.
            store_url: projects_store.then(|| {
                let scheme = if tls_cert.is_some() { "https" } else { "http" };
                match listener.local_addr() {
                    Ok(addr) if addr.ip().is_ipv6() && addr.ip().is_loopback() => format!("{scheme}://[::1]:{}", addr.port()),
                    Ok(addr) => format!("{scheme}://127.0.0.1:{}", addr.port()),
                    Err(_) => format!("{scheme}://127.0.0.1:{}", bind.rsplit(':').next().unwrap_or("8088")),
                }
            }),
        };
    }
    match session_executable {
        Some(executable) => {
            let executable = std::fs::canonicalize(&executable).unwrap_or(executable);
            // The session reaches this server on loopback unless told otherwise.
            let plm_url = session_url.unwrap_or_else(|| {
                let scheme = if tls_cert.is_some() { "https" } else { "http" };
                match listener.local_addr() {
                    Ok(addr) if addr.ip() == std::net::IpAddr::V6(std::net::Ipv6Addr::LOCALHOST) => format!("{scheme}://[::1]:{}", addr.port()),
                    Ok(addr) => format!("{scheme}://127.0.0.1:{}", addr.port()),
                    Err(_) => format!("{scheme}://127.0.0.1:{}", bind.rsplit(':').next().unwrap_or("8088")),
                }
            });
            if session_sandbox {
                // Never run a session unconfined that the operator did not
                // say may be: no sandbox here means no sessions.
                if let Err(reason) = brep_plm::cad_sandbox::available() {
                    eprintln!("brep-plm: cannot turn on CAD sessions: {reason}. Add --cad-sessions-unsandboxed to run them without it, as this server's own account.");
                    std::process::exit(1);
                }
                if brep_plm::cad_sandbox::url_port(&plm_url).is_none() {
                    eprintln!("brep-plm: --cad-sessions-url {plm_url} names no port the sandbox can allow");
                    std::process::exit(1);
                }
            }
            if tls_cert.is_some() {
                eprintln!("brep-plm: note: CAD sessions on the server need a TLS-terminating proxy in front; the built-in TLS does not carry their WebSocket yet");
            }
            config.cad_sessions = Some(brep_plm::cad_sessions::Config { executable, plm_url, limits: session_limits, sandbox: session_sandbox });
        }
        None if session_url.is_some() || !session_sandbox => {
            eprintln!("brep-plm: --cad-sessions-url and --cad-sessions-unsandboxed need --cad-sessions-executable");
            usage();
        }
        None => {}
    }
    let (db, seeded) = match Db::open_with_scripts(&data, scripts) {
        Ok(opened) => opened,
        Err(error) => {
            eprintln!("brep-plm: cannot open {data}: {error}");
            std::process::exit(1);
        }
    };

    if let Some(password) = seeded {
        // Printed once, to stdout, and never stored in recoverable form.
        println!("\n  ── first run ──────────────────────────────────────────");
        println!("  an administrator account was created:");
        println!("      username  admin");
        println!("      password  {password}");
        println!("  this password is shown ONCE and is not recoverable.");
        println!("  ───────────────────────────────────────────────────────\n");
    }

    if config.cad_app_dir.is_none() {
        config.cad_app_dir = Some(std::path::Path::new(&data).join(brep_plm::cad::DEFAULT_DIR));
    }
    if let Some(dir) = &config.cad_app_dir {
        let state = if dir.join("web/index.html").is_file() { "" } else { " (no web/index.html there yet)" };
        println!("brep-plm: CAD app from {}{state}", dir.display());
    }
    if let Some(dir) = &config.web_dir {
        println!("brep-plm: live frontend overrides from {} (embedded fallback)", dir.display());
    }
    let db = db.with_config(config);
    println!("brep-plm: scripts in {}", db.scripts().dir().display());
    if db.security().config.lock_script_editor {
        println!("brep-plm: the in-browser script editor is locked off");
    }
    let db = Arc::new(db);
    // The agents' shared sign-in folder, 0700, unless the operator gives
    // their own CODEX_HOME to the workspaces.
    {
        let host = &db.security().config.project_workspaces;
        let home = brep_plm::agents::codex_home(&brep_plm::agents::shared_codex_home(db.root()), &host.pass_env, &|name| std::env::var_os(name));
        if !home.from_operator {
            if let Err(error) = brep_plm::agents::ensure_private(&home.path) {
                eprintln!("brep-plm: could not make the Codex folder {}: {error}", home.path.display());
            }
        }
    }
    // A session never outlives the server that ran it: what an earlier run
    // left (directories, tokens) goes now, before anything can start one.
    let swept = brep_plm::cad_sessions::Manager::sweep(db.root());
    match db.revoke_cad_session_tokens(None) {
        Ok(tokens) if swept + tokens > 0 => println!("brep-plm: removed {swept} CAD session folder(s) and {tokens} session token(s) left by an earlier run"),
        Ok(_) => {}
        Err(error) => eprintln!("brep-plm: revoking old CAD session tokens: {}", error.message),
    }
    if let Some(sessions) = &db.security().config.cad_sessions {
        let l = &sessions.limits;
        println!(
            "brep-plm: CAD sessions on the server are ON with {} (one per user, {} in total, {} min idle, {} h at most, {} MB each, nice {})",
            sessions.executable.display(), l.total, l.idle.as_secs() / 60, l.max_life.as_secs() / 3600, l.memory_bytes >> 20, l.nice
        );
        if sessions.sandbox {
            println!("brep-plm: each CAD session runs in a sandbox ({})", brep_plm::cad_sandbox::DESCRIPTION);
        } else {
            println!("brep-plm: CAD sessions run WITHOUT a sandbox, as this server's own account (--cad-sessions-unsandboxed)");
        }
        api::cad_sessions::spawn_ticker(db.clone());
    }
    let swept = brep_plm::project_workspaces::Manager::sweep(db.root());
    if swept > 0 {
        println!("brep-plm: removed the run files of {swept} project workspace(s) left by an earlier run");
    }
    {
        use brep_plm::project_workspaces::Mode;
        let host = &db.security().config.project_workspaces;
        match (&host.executable, host.mode) {
            (_, Mode::Forbidden) => println!("brep-plm: project workspaces are OFF (--no-project-workspaces)"),
            (None, _) => {}
            (Some(executable), mode) => {
                let how = if mode == Mode::Forced { "ON (--project-workspaces)" } else { "an administrator's choice (Settings)" };
                println!(
                    "brep-plm: project workspaces are {how} with {}{}; NOT sandboxed",
                    executable.display(),
                    if host.hosts_rooms { "" } else { " (it does not list --workspace PROJECT: rooms may not start)" }
                );
                if let Some(config) = api::projects::effective_config(&db) {
                    let l = &config.limits;
                    println!(
                        "brep-plm: project workspaces are ON now ({} at once, {} min idle, {} MB each, nice {}{})",
                        l.total, l.idle.as_secs() / 60, l.memory_bytes >> 20, l.nice,
                        if host.limits.is_some() { ", limits from the command line" } else { "" }
                    );
                }
                api::projects::spawn_ticker(db.clone());
            }
        }
    }
    let every = db.security().config.backup_every_minutes;
    if every > 0 {
        println!(
            "brep-plm: a backup every {every} minute(s) into {}",
            db.security().config.backup_dir.as_ref().map(|d| d.display().to_string()).unwrap_or_default()
        );
        let scheduled = Arc::clone(&db);
        tokio::spawn(async move {
            let mut tick = tokio::time::interval(std::time::Duration::from_secs(every * 60));
            tick.tick().await; // the first tick is immediate; the first backup is one period in
            loop {
                tick.tick().await;
                let db = Arc::clone(&scheduled);
                match tokio::task::spawn_blocking(move || db.backup_now("schedule")).await {
                    Ok(Ok(last)) => println!("brep-plm: backup {} ({} files, {} bytes)", last.file, last.files, last.size),
                    Ok(Err(error)) => eprintln!("brep-plm: scheduled backup failed: {}", error.message),
                    Err(error) => eprintln!("brep-plm: scheduled backup panicked: {error}"),
                }
            }
        });
    }
    // The worker started with the server, as the administrator's Start does
    // (a container or a service restarted after a reboot has it running
    // again). The listener is bound: its sign-in waits in the backlog until
    // the router serves.
    if worker_start {
        match db.start_bake_worker() {
            Ok(_) => println!("brep-plm: bake worker started"),
            Err(error) => eprintln!("brep-plm: could not start the bake worker: {}", error.message),
        }
    }
    let worker_db = db.clone();
    let app = api::router(db);
    let shutdown = async move {
        #[cfg(unix)]
        {
            let mut terminate = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate()).expect("SIGTERM handler");
            tokio::select! { _ = tokio::signal::ctrl_c() => {}, _ = terminate.recv() => {} }
        }
        #[cfg(not(unix))]
        let _ = tokio::signal::ctrl_c().await;
        if let Err(error) = worker_db.stop_bake_worker() {
            eprintln!("brep-plm: stopping bake worker: {error}");
        }
        let sessions_db = worker_db.clone();
        let _ = tokio::task::spawn_blocking(move || {
            sessions_db.stop_cad_sessions();
            sessions_db.project_workspaces().stop_all();
        })
        .await;
        println!("\nbrep-plm: shutting down");
    };
    // One line naming the address actually bound, so a runner that asked
    // for port 0 learns the port without racing for one itself.
    match listener.local_addr() {
        Ok(addr) => println!("brep-plm: listening on {addr}"),
        Err(error) => eprintln!("brep-plm: cannot read the bound address: {error}"),
    }
    if let Some(tls) = tls {
        println!("brep-plm: serving {data} over https");
        brep_plm::tls::serve(listener, app, tls, shutdown).await;
        return;
    }
    println!("brep-plm: serving {data} over http");
    let service = app.into_make_service_with_connect_info::<std::net::SocketAddr>();
    if let Err(error) = axum::serve(listener, service).with_graceful_shutdown(shutdown).await {
        eprintln!("brep-plm: {error}");
        std::process::exit(1);
    }
}

/// Pull `--flag value` pairs out of the arguments.
fn flags(args: impl Iterator<Item = String>, known: &[&str]) -> std::collections::BTreeMap<String, String> {
    let mut out = std::collections::BTreeMap::new();
    let mut args = args;
    while let Some(flag) = args.next() {
        if !known.contains(&flag.as_str()) {
            eprintln!("brep-plm: unknown option '{flag}'");
            usage();
        }
        let value = args.next().unwrap_or_else(|| usage());
        out.insert(flag, value);
    }
    out
}

/// `brep-plm backup`: a consistent backup, while a server runs or not.
fn backup(args: impl Iterator<Item = String>) -> ! {
    let f = flags(args, &["--data", "--scripts", "--out"]);
    let data = std::path::PathBuf::from(f.get("--data").cloned().unwrap_or_else(|| DEFAULT_DATA.into()));
    let Some(out) = f.get("--out").map(std::path::PathBuf::from) else {
        eprintln!("brep-plm: backup needs --out <file.tar.gz>");
        usage()
    };
    let scripts = f.get("--scripts").map(std::path::PathBuf::from);
    match brep_plm::backup::backup(&data, scripts.as_deref(), &out) {
        Ok(manifest) => {
            println!(
                "brep-plm: backed up {} to {}: {} files, {} bytes of data, seq {}{}",
                data.display(),
                out.display(),
                manifest.files.len(),
                manifest.total_size(),
                manifest.seq,
                if manifest.attempts > 1 { format!(", {} tries", manifest.attempts) } else { String::new() }
            );
            if let Some(notice) = manifest.adjusted_notice() {
                println!("brep-plm: note: {notice}");
            }
            std::process::exit(0)
        }
        Err(error) => {
            eprintln!("brep-plm: backup {}: {error}", data.display());
            std::process::exit(1)
        }
    }
}

/// `brep-plm restore`: into an empty directory, every file checked.
fn restore(args: impl Iterator<Item = String>) -> ! {
    let f = flags(args, &["--from", "--data"]);
    let (Some(from), Some(data)) = (f.get("--from"), f.get("--data")) else {
        eprintln!("brep-plm: restore needs --from <file.tar.gz> and --data <new dir>");
        usage()
    };
    match brep_plm::backup::restore(std::path::Path::new(from), std::path::Path::new(data)) {
        Ok(manifest) => {
            println!(
                "brep-plm: restored {} files ({} bytes) into {}, seq {}; serve it with --data {data}",
                manifest.files.len(),
                manifest.total_size(),
                data,
                manifest.seq
            );
            if let Some(notice) = manifest.adjusted_notice() {
                println!("brep-plm: note: {notice}");
            }
            std::process::exit(0)
        }
        Err(error) => {
            eprintln!("brep-plm: restore {from}: {error}");
            std::process::exit(1)
        }
    }
}

/// `brep-plm export`: the metadata as JSON, or parts or structure as CSV.
fn export(args: impl Iterator<Item = String>) -> ! {
    let f = flags(args, &["--data", "--out", "--format"]);
    let data = std::path::PathBuf::from(f.get("--data").cloned().unwrap_or_else(|| DEFAULT_DATA.into()));
    let Some(out) = f.get("--out") else {
        eprintln!("brep-plm: export needs --out <file>");
        usage()
    };
    let format = f.get("--format").map(String::as_str).unwrap_or("json");
    let state = match brep_plm::backup::load_snapshot(&data) {
        Ok(state) => state,
        Err(error) => {
            eprintln!("brep-plm: export {}: {error}", data.display());
            std::process::exit(1)
        }
    };
    let text = match format {
        "json" => serde_json::to_string_pretty(&brep_plm::backup::export_json(&state)).expect("JSON"),
        "parts-csv" => brep_plm::backup::parts_csv(&state),
        "structure-csv" => brep_plm::backup::structure_csv(&state),
        other => {
            eprintln!("brep-plm: --format is json, parts-csv or structure-csv, not '{other}'");
            usage()
        }
    };
    if let Err(error) = std::fs::write(out, text) {
        eprintln!("brep-plm: export {out}: {error}");
        std::process::exit(1)
    }
    println!("brep-plm: exported {} parts from {} to {out} ({format})", state.parts.len(), data.display());
    std::process::exit(0)
}
