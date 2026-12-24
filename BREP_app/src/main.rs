//! Native entry: `brep-app [--mcp [--mcp-port PORT] [--session-root DIR]]`.
//!
//! Opens a real OS window (winit, via eframe) whose wgpu device drives the
//! shared `brep-render` engine. Needs a display + GPU to actually run; on a
//! headless box this still `cargo build`s (the CI/gate signal), and the web
//! target (`lib.rs` + `WebRunner`) is the interactive verification path.
//!
//! `--mcp` embeds the MCP server (src/mcp.rs): the window becomes a session an
//! AI agent drives over `http://127.0.0.1:PORT/mcp`, and the terminal prints
//! how to configure Claude Code or Codex for it.
//!
//! `--kicad-library` is the one flag that opens a DIFFERENT window: the minimal
//! KiCad importer (`panels/kicad_library.rs`), which clones KiCad's own
//! libraries with git or reads the install on this machine, and writes each part it
//! imports into the model store as a document. No viewport, no workbench —
//! which is also why it runs where the CAD window might not.
//!
//! On Windows the executable is a GUI program (`windows_subsystem`), so a
//! Start-menu launch opens no console window beside the CAD window. Given any
//! argument it attaches to the console it was started from
//! ([`windows_console::attach_parent`]), so `--version`, `--plm-check`, the
//! other terminal commands and `--mcp`'s instructions still print there, and
//! their exit codes reach the caller. From Explorer there is no such console
//! and nothing changes.

// A GUI program on Windows: no console window of its own.
#![cfg_attr(windows, windows_subsystem = "windows")]

#[cfg(not(target_arch = "wasm32"))]
#[global_allocator]
static NATIVE_ALLOCATOR: rusty_alloc_api::RustyAlloc = rusty_alloc_api::RustyAlloc;

#[cfg(not(target_arch = "wasm32"))]
const USAGE: &str = "usage: brep-app [FILE] [--mcp] [--mcp-port PORT] [--session-root DIR] [--plm-url URL] [--plm-token-file FILE]
       brep-app --stream ADDR [--stream-token-file FILE] [--stream-origin ORIGIN]... [--stream-until-stdin-closes] [--mcp ...] [FILE]
       brep-app --kicad-library
       brep-app --install-file-associations | --uninstall-file-associations
       brep-app --plm-configure URL [--plm-token-file FILE] | --plm-forget | --plm-show | --plm-check
       brep-app --bake-worker [--plm-url URL] [--plm-token-file FILE] [--once | --poll SECS]

  FILE                open this document in a tab at startup (what a file
                      association hands us on a double click): a part (.nbrep),
                      a family seed (.fbrep) or a template (.tbrep); a STEP,
                      IGES, OpenCASCADE BRep (.brep), FreeCAD (.FCStd), STL, 3MF,
                      OBJ or KiCad file is IMPORTED (as File > Import does) into
                      a new untitled tab named after it
  --mcp               embed the MCP server: agents drive this window over http://127.0.0.1:PORT/mcp
  --mcp-instance NAME named persistent MCP state (default desktop; also used by the editor)
  --mcp-state-dir DIR explicit MCP journal directory
  --mcp-ephemeral     disable MCP journal persistence for this launch
  --mcp-port PORT     the port to listen on (default 8765)
  --stream ADDR       run headless (no window, no display) and stream the whole GUI to a
                      web page at http://ADDR/stream/, taking its input (ADDR: PORT,
                      HOST or HOST:PORT; default host 127.0.0.1, port 8770)
  --stream-token-file FILE
                      where the stream's session token is written (default: the config dir)
  --stream-origin ORIGIN
                      a page origin allowed to open the stream's WebSocket (repeatable;
                      `*` for any); the server's own origin is always allowed
  --stream-until-stdin-closes
                      end the streamed session when standard input closes (the
                      launching program closed it or exited)
  --stream-port-file FILE
                      write the port the stream listens on to FILE once it is
                      bound (for ADDR port 0: the system picks a free one)
  --files-root DIR    confine the app's file browser and every file path it is
                      given to DIR (a session a server runs for a user)
  --plm-open part/<part>/rev/<revision>
                      open that PLM revision once signed in (the PLM's Open in
                      CAD; needs a PLM, from --plm-url or the config dir)
  --session-root DIR  where MCP sessions keep screenshots and call logs (default: the OS temp dir)
  --kicad-library     open the KiCad importer instead of the CAD window: clone
                      KiCad's symbol, footprint and 3D-model libraries (git), or import
                      parts from the KiCad installed here, saving each as a document
  --install-file-associations
                      make THIS executable the opener for .nbrep, .fbrep and
                      .tbrep files, for the current user, offer it (not as the
                      default) for STEP, IGES, OpenCASCADE BRep, FreeCAD,
                      STL, 3MF and OBJ files, and print what was written
  --uninstall-file-associations
                      remove that association again
  --plm-url URL       connect this session to the PLM server at URL (overrides
                      BREP_PLM_URL, which overrides plm.json in the config dir)
  --plm-token-file FILE
                      read this session's PLM API token from FILE (overrides
                      BREP_PLM_TOKEN, which overrides the config dir's plm-token)
  --plm-configure URL write plm.json (and, with --plm-token-file, plm-token at mode
                      0600) into the config dir and exit: the no-prompt setup an
                      installer script runs. With no PLM configured the app is
                      the file-based app
  --plm-forget        remove plm.json and plm-token from the config dir and exit
  --plm-show          print the PLM server this launch would use, and from where,
                      and exit (the token is never printed)
  --plm-check         sign in to that server and check it serves this version of
                      the app, exactly as a window launch would, and exit: 0 when
                      it connects, 1 with the refusal when it does not
  --version           print `brep-app <version>` and exit
  --bake-worker       run as the PLM's headless bake worker, with no window:
                      build each queued family member or template copy, keep
                      it or report why it failed, one line per job. It finds
                      its server and token as --plm-url / --plm-token-file do
    --once            one pass over the queue, then exit
    --poll SECS       seconds between passes when the queue is empty (default 30)
  -h, --help          this text";

/// What the command line asked for.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Debug, PartialEq, Default)]
struct Launch {
    mcp: bool,
    mcp_port: Option<u16>,
    mcp_instance: Option<String>,
    mcp_state_dir: Option<std::path::PathBuf>,
    mcp_ephemeral: bool,
    session_root: Option<std::path::PathBuf>,
    /// `--stream ADDR`: run headless and stream the GUI.
    stream: Option<String>,
    stream_token_file: Option<std::path::PathBuf>,
    stream_origins: Vec<String>,
    stream_until_stdin_closes: bool,
    /// `--stream-port-file`: where the bound port is written.
    stream_port_file: Option<std::path::PathBuf>,
    /// `--files-root`: the one folder this session may reach on disk.
    files_root: Option<std::path::PathBuf>,
    /// `--plm-open`: a PLM revision key to open once signed in.
    plm_open: Option<String>,
    help: bool,
    /// `--version`: print the app's version and exit.
    version: bool,
    /// A document to open at startup: the positional argument, which is also
    /// what a `.desktop` `Exec=… %f` or a Windows `shell\open\command` passes.
    open: Option<std::path::PathBuf>,
    /// `Some(true)` install, `Some(false)` uninstall. Neither opens a window.
    associations: Option<bool>,
    /// Open the KiCad importer instead of the CAD window.
    kicad_library: bool,
    /// `--plm-url` / `--plm-token-file`: this launch's PLM overrides (plan D5).
    plm: brep_app::plm::config::Flags,
    /// A terminal PLM config command; none of them opens a window.
    plm_command: Option<PlmCommand>,
}

/// `--plm-configure URL`, `--plm-forget`, `--plm-show`.
#[cfg(not(target_arch = "wasm32"))]
#[derive(Debug, PartialEq)]
enum PlmCommand {
    Configure(String),
    Forget,
    Show,
    Check,
}

#[cfg(not(target_arch = "wasm32"))]
fn parse_args(args: impl IntoIterator<Item = String>) -> Result<Launch, String> {
    let mut launch = Launch::default();
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--mcp" => launch.mcp = true,
            "--mcp-instance" => launch.mcp_instance = Some(args.next().ok_or("--mcp-instance needs a name")?),
            "--mcp-state-dir" => launch.mcp_state_dir = Some(args.next().ok_or("--mcp-state-dir needs a directory")?.into()),
            "--mcp-ephemeral" => launch.mcp_ephemeral = true,
            "--mcp-port" => {
                let value = args.next().ok_or("--mcp-port needs a port number")?;
                launch.mcp_port = Some(value.parse().map_err(|_| format!("--mcp-port: `{value}` is not a port number"))?);
            }
            "--session-root" => {
                launch.session_root = Some(args.next().ok_or("--session-root needs a directory")?.into());
            }
            "--stream" => launch.stream = Some(args.next().ok_or("--stream needs an address (PORT, HOST or HOST:PORT)")?),
            "--stream-token-file" => launch.stream_token_file = Some(args.next().ok_or("--stream-token-file needs a file")?.into()),
            "--stream-origin" => launch.stream_origins.push(args.next().ok_or("--stream-origin needs an origin")?),
            "--stream-until-stdin-closes" => launch.stream_until_stdin_closes = true,
            "--stream-port-file" => launch.stream_port_file = Some(args.next().ok_or("--stream-port-file needs a file")?.into()),
            "--files-root" => launch.files_root = Some(args.next().ok_or("--files-root needs a directory")?.into()),
            "--plm-open" => {
                let key = args.next().ok_or("--plm-open needs a revision key, part/<part>/rev/<revision>")?;
                let parsed = brep_app::panels::plm_launch::open_key(&format!("open={key}"))
                    .ok_or_else(|| format!("--plm-open: `{key}` is not part/<part>/rev/<revision>"))?;
                launch.plm_open = Some(parsed);
            }
            "--kicad-library" => launch.kicad_library = true,
            "--install-file-associations" => launch.associations = Some(true),
            "--uninstall-file-associations" => launch.associations = Some(false),
            "--plm-url" => launch.plm.url = Some(args.next().ok_or("--plm-url needs the server's URL")?),
            "--plm-token-file" => {
                launch.plm.token_file = Some(args.next().ok_or("--plm-token-file needs a file")?.into());
            }
            "--plm-configure" => {
                let url = args.next().ok_or("--plm-configure needs the server's URL")?;
                set_plm_command(&mut launch, PlmCommand::Configure(url))?;
            }
            "--plm-forget" => set_plm_command(&mut launch, PlmCommand::Forget)?,
            "--plm-show" => set_plm_command(&mut launch, PlmCommand::Show)?,
            "--plm-check" => set_plm_command(&mut launch, PlmCommand::Check)?,
            "-h" | "--help" => launch.help = true,
            "--version" => launch.version = true,
            // A lone path is the document to open. Anything else beginning with
            // `-` is a typo rather than a file name, and saying so beats opening
            // a window that silently ignored it.
            other if other.starts_with('-') => return Err(format!("unknown argument `{other}`")),
            path if launch.open.is_none() => launch.open = Some(path.into()),
            extra => return Err(format!("only one document can be opened at a time (`{extra}` is the second)")),
        }
    }
    if usize::from(launch.mcp_instance.is_some()) + usize::from(launch.mcp_state_dir.is_some()) + usize::from(launch.mcp_ephemeral) > 1 {
        return Err("give only one of --mcp-instance, --mcp-state-dir, --mcp-ephemeral".into());
    }
    if (launch.stream_token_file.is_some() || !launch.stream_origins.is_empty() || launch.stream_until_stdin_closes || launch.stream_port_file.is_some()) && launch.stream.is_none() {
        return Err("--stream-token-file, --stream-origin, --stream-port-file and --stream-until-stdin-closes need --stream".into());
    }
    if launch.plm_open.is_some() && (launch.open.is_some() || launch.kicad_library || launch.associations.is_some()) {
        return Err("--plm-open opens a PLM revision; it does not combine with a file, --kicad-library or the association flags".into());
    }
    if launch.stream.is_some() && (launch.kicad_library || launch.associations.is_some()) {
        return Err("--stream streams the CAD window; it does not combine with --kicad-library or the association flags".into());
    }
    if (launch.mcp_port.is_some() || launch.session_root.is_some()) && !launch.mcp {
        return Err("--mcp-port and --session-root need --mcp".into());
    }
    if launch.associations.is_some() && (launch.mcp || launch.open.is_some() || launch.kicad_library) {
        return Err("--install-file-associations / --uninstall-file-associations do not open a window".into());
    }
    // The importer is a window of its own: it has no document to open and no
    // automation session to be driven as.
    if launch.kicad_library && (launch.mcp || launch.open.is_some()) {
        return Err("--kicad-library opens the KiCad importer, not a document or an MCP session".into());
    }
    if let Some(command) = &launch.plm_command {
        if launch.mcp || launch.open.is_some() || launch.kicad_library || launch.associations.is_some() {
            return Err("--plm-configure / --plm-forget / --plm-show / --plm-check do not open a window".into());
        }
        // Configure writes the URL it names; a second URL would be ignored.
        if matches!(command, PlmCommand::Configure(_)) && launch.plm.url.is_some() {
            return Err("--plm-configure takes the URL itself; drop --plm-url".into());
        }
        if matches!(command, PlmCommand::Forget) && (launch.plm.url.is_some() || launch.plm.token_file.is_some()) {
            return Err("--plm-forget takes no --plm-url or --plm-token-file".into());
        }
    }
    Ok(launch)
}

#[cfg(not(target_arch = "wasm32"))]
fn set_plm_command(launch: &mut Launch, command: PlmCommand) -> Result<(), String> {
    if launch.plm_command.is_some() {
        return Err("give one of --plm-configure, --plm-forget, --plm-show, --plm-check".into());
    }
    launch.plm_command = Some(command);
    Ok(())
}

/// Run a terminal PLM config command against the app's config directory and
/// exit: 0 when it did what it says, 1 when it could not (the sentence is on
/// stderr). No prompt, so an installer script can run it unattended.
#[cfg(not(target_arch = "wasm32"))]
fn run_plm_command(command: &PlmCommand, flags: &brep_app::plm::config::Flags) -> ! {
    use brep_app::plm::config;
    let dir = config::app_config_dir();
    let result = match command {
        PlmCommand::Configure(url) => {
            let token = match &flags.token_file {
                Some(path) => std::fs::read_to_string(path)
                    .map(Some)
                    .map_err(|e| format!("--plm-token-file {}: {e}", path.display())),
                None => Ok(None),
            };
            token
                .and_then(|token| config::write(&dir, url, token.as_deref()))
                .and_then(|()| config::resolve(&dir, &|_| None, &config::Flags::default()))
                .map(|written| config::describe(written.as_ref(), &dir))
                .map(|shown| format!("wrote {}\n{shown}", dir.display()))
        }
        PlmCommand::Forget => config::forget(&dir).map(|removed| {
            if removed.is_empty() {
                format!("no PLM configured in {}: nothing to remove\n", dir.display())
            } else {
                removed.iter().map(|p| format!("removed {}\n", p.display())).collect()
            }
        }),
        PlmCommand::Show => config::resolve(&dir, &|name| std::env::var(name).ok(), flags)
            .map(|resolved| config::describe(resolved.as_ref(), &dir)),
        PlmCommand::Check => config::resolve(&dir, &|name| std::env::var(name).ok(), flags).and_then(|resolved| {
            let config = resolved.ok_or_else(|| config::describe(None, &dir).trim_end().to_string())?;
            let url = config.url.clone();
            brep_app::store::check_native_plm(dir.clone(), config)
                .map(|()| format!("connected to {url}: signed in, and it serves brep-app {}\n", env!("CARGO_PKG_VERSION")))
                .map_err(|e| format!("PLM at {url}: {e}"))
        }),
    };
    match result {
        Ok(text) => {
            print!("{text}");
            std::process::exit(0)
        }
        Err(e) => {
            eprintln!("brep-app: {e}");
            std::process::exit(1)
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn main() -> eframe::Result<()> {
    // Started as a code-mode worker (the app spawning itself for a script):
    // run it, done — no window, no console.
    #[cfg(feature = "mcp")]
    if brep_mcp_core::cad::code::worker_entry() {
        return Ok(());
    }
    #[cfg(windows)]
    if std::env::args_os().len() > 1 {
        windows_console::attach_parent();
    }
    let _ = brep_app::logger::try_init();
    // The PLM bake worker (plan S10) takes its own flags and opens no window.
    if std::env::args().nth(1).as_deref() == Some("--bake-worker") {
        std::process::exit(brep_app::plm::bake::worker_main(std::env::args().skip(2)));
    }
    // `--workspace PROJECT [...]`: this app, with PROJECT's workspace room
    // started in it once it exists (`brep_app::project_workspace`). Its
    // arguments are its own; the app is otherwise launched as with none.
    #[cfg(feature = "workspace")]
    let workspace = {
        let args: Vec<std::ffi::OsString> = std::env::args_os().skip(1).collect();
        if args.iter().any(|a| a == "--help" || a == "-h") && args.first().is_some_and(|a| a == "--workspace") {
            println!("{}", brep_app::project_workspace::usage());
            return Ok(());
        }
        match brep_app::project_workspace::command_line(&args) {
            None => None,
            Some(Ok(command_line)) => Some(command_line),
            Some(Err(e)) => {
                eprintln!("brep-app --workspace: {e}\n{}", brep_app::project_workspace::usage());
                std::process::exit(2);
            }
        }
    };
    #[cfg(feature = "workspace")]
    let app_args: Vec<String> = if workspace.is_some() { Vec::new() } else { std::env::args().skip(1).collect() };
    #[cfg(not(feature = "workspace"))]
    let app_args: Vec<String> = std::env::args().skip(1).collect();
    #[allow(unused_mut)]
    let mut launch = match parse_args(app_args.into_iter()) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("brep-app: {e}\n{USAGE}");
            std::process::exit(2);
        }
    };
    if launch.help {
        println!("{USAGE}");
        #[cfg(feature = "workspace")]
        println!("\n{}", brep_app::project_workspace::usage());
        return Ok(());
    }
    // One line an installer script compares with the server's
    // `min_client_version` (plan S12).
    if launch.version {
        println!("brep-app {}", env!("CARGO_PKG_VERSION"));
        return Ok(());
    }

    // The association commands are terminal: they write the platform's records
    // and exit, opening no window. A step that failed exits non-zero so a
    // packaging script can tell, while still printing what DID land.
    if let Some(install) = launch.associations {
        let (action, steps) = if install {
            ("install", brep_app::file_association::install())
        } else {
            ("uninstall", brep_app::file_association::uninstall())
        };
        print!("{}", brep_app::file_association::report(action, &steps));
        // A missing refresh tool is a warning; only a record that could not
        // be written fails the command.
        let failed = brep_app::file_association::failures(&steps);
        std::process::exit(if failed == 0 { 0 } else { 1 });
    }

    if let Some(command) = &launch.plm_command {
        run_plm_command(command, &launch.plm);
    }

    // Before any store exists: every file door checks the root from here on.
    if let Some(dir) = &launch.files_root {
        if let Err(e) = brep_app::files_root::set(dir) {
            eprintln!("brep-app: {e}");
            std::process::exit(1);
        }
    }

    // The PLM this launch would use (plan D5). No URL from any source is
    // `Ok(None)`, having read nothing but two absent files: the file-based app,
    // built exactly as before the PLM existed. A PLM asked for but unusable as
    // written is said here and on the first frame, and the session starts on
    // the file stores — a PLM never makes the app fail to start.
    let plm = brep_app::plm::config::resolve(
        &brep_app::plm::config::app_config_dir(),
        &|name| std::env::var(name).ok(),
        &launch.plm,
    );
    match &plm {
        Ok(None) => {}
        Ok(Some(config)) => log::info!("PLM configured: {} (from the {})", config.url, config.url_source.describe()),
        Err(e) => eprintln!("brep-app: PLM config: {e}; this session uses the file stores"),
    }

    // The editor can create the embedded server before the HTTP listener is started.
    // Freeze its identity before constructing any window, including plain launches.
    #[cfg(feature = "mcp")]
    if let Err(error) = brep_app::mcp::configure_state(&brep_mcp_core::launch_state::Policy {
        instance: launch.mcp_instance.clone(),
        state_dir: launch.mcp_state_dir.clone(),
        ephemeral: launch.mcp_ephemeral,
    }) {
        eprintln!("brep-app: MCP state: {error}");
        if launch.mcp { std::process::exit(1); }
    }

    #[cfg(feature = "mcp")]
    let mcp = if launch.mcp {
        // Bind first: a port in use is a launch error, not a window without
        // its server. ONE port — the one asked for — where the Info window's
        // button walks a range: a script wants the address it named. The
        // instructions print from the address actually bound; `launch` is the
        // same sequence the button runs later.
        let port = launch.mcp_port.unwrap_or(brep_app::mcp::DEFAULT_PORT);
        let mcp = match brep_app::mcp::launch([port], launch.session_root.clone()) {
            Ok(l) => l,
            Err(e) => {
                eprintln!("brep-app: {e}");
                std::process::exit(1);
            }
        };
        println!("{}", mcp.instructions());
        Some(mcp)
    } else {
        None
    };
    #[cfg(not(feature = "mcp"))]
    if launch.mcp || launch.mcp_instance.is_some() || launch.mcp_state_dir.is_some() || launch.mcp_ephemeral {
        eprintln!("brep-app: this build has no MCP server (built without the `mcp` feature)");
        std::process::exit(1);
    }

    // A workspace host with no display (a PLM server) runs this app without a
    // window: the stream host, on a loopback port, in this same process.
    #[cfg(all(feature = "workspace", feature = "mcp"))]
    if let Some(command_line) = &workspace {
        if !has_display() {
            launch.stream = Some("127.0.0.1:0".into());
            launch.stream_until_stdin_closes = command_line.until_stdin_closes;
        }
    }

    // Bind the stream's port first, as --mcp does: a port in use is a launch
    // error, not a session nobody can reach.
    #[cfg(feature = "mcp")]
    let stream = match &launch.stream {
        Some(addr) => {
            let cfg = brep_app::stream::StreamConfig { addr: addr.clone(), token_file: launch.stream_token_file.clone(), origins: launch.stream_origins.clone() };
            match brep_app::stream::bind(&cfg) {
                Ok((listener, token, token_path)) => {
                    let addr = listener.local_addr().map(|a| a.to_string()).unwrap_or_else(|_| addr.clone());
                    if !listener.local_addr().is_ok_and(|a| a.ip().is_loopback()) {
                        eprintln!("brep-app --stream: listening beyond loopback; put TLS in front (a reverse proxy)");
                    }
                    println!("brep-app --stream: serving the GUI at http://{addr}/stream/");
                    println!("brep-app --stream: session token in {} (readable by you only)", token_path.display());
                    // The owner asked for the token on the terminal too (2026-11-29). The
                    // ready-to-open link carries it after `#`, which a browser never sends
                    // to a server, so it stays out of request logs.
                    println!("brep-app --stream: session token: {token}");
                    println!("brep-app --stream: open http://{addr}/stream/#token={token}");
                    if let Some(path) = &launch.stream_port_file {
                        let port = listener.local_addr().map(|a| a.port()).unwrap_or(0);
                        // Written whole, then renamed: a reader never sees half a number.
                        let partial = path.with_extension("partial");
                        if let Err(e) = std::fs::write(&partial, port.to_string()).and_then(|()| std::fs::rename(&partial, path)) {
                            eprintln!("brep-app --stream: --stream-port-file {}: {e}", path.display());
                            std::process::exit(1);
                        }
                    }
                    // A windowless workspace host: the room's editors who open
                    // CAD see this stream.
                    #[cfg(feature = "workspace")]
                    if let (Some(_), Ok(local)) = (&workspace, listener.local_addr()) {
                        brep_app::project_workspace::offer_stream(local, token.clone());
                    }
                    Some(brep_app::stream::Serve { listener, token, token_file: token_path, origins: cfg.origins, until_stdin_closes: launch.stream_until_stdin_closes, stop_to: None })
                }
                Err(e) => {
                    eprintln!("brep-app --stream: {e}");
                    std::process::exit(1);
                }
            }
        }
        None => None,
    };
    #[cfg(not(feature = "mcp"))]
    if launch.stream.is_some() {
        eprintln!("brep-app: this build has no stream server (built without the `mcp` feature)");
        std::process::exit(1);
    }

    let native_options = eframe::NativeOptions {
        // egui's frame render pass stays single-sample so the viewport blit
        // pipeline (also single-sample) matches; the engine does its own 4x MSAA
        // inside the offscreen render.
        multisampling: 0,
        // Toolbar controls wrap to the available width on native and web.
        ..Default::default()
    };
    // The desktop loop (not `eframe::run_native`): application commands
    // dispatch without waiting for a frame, which a hidden window never gets.
    let create: brep_app::desktop_loop::Create<'_> = Box::new(move |cc, waker| {
            brep_app::fonts::install(&cc.egui_ctx);
            let plm_store = |store| brep_app::automation::AppOptions { store: Some(store), ..Default::default() };
            #[allow(unused_mut)]
            let mut app = match plm {
                Ok(None) => brep_app::app::BrepApp::new(cc).map_err(|e| e.to_string())?,
                // Hydrated before the first frame, as the browser hydrates
                // IndexedDB before `WebRunner::start`: every read from here on
                // is synchronous and assumes a complete mirror.
                Ok(Some(config)) => {
                    let ctx = cc.egui_ctx.clone();
                    brep_app::plm::native::set_wake(move || ctx.request_repaint());
                    let store = brep_app::store::boot_native_store(brep_app::plm::config::app_config_dir(), config);
                    brep_app::app::BrepApp::new_with(cc, plm_store(store)).map_err(|e| e.to_string())?
                }
                Err(e) => {
                    let store = brep_app::store::file_store_with_notice(
                        brep_app::plm::config::app_config_dir(),
                        format!("PLM config: {e}"),
                    );
                    brep_app::app::BrepApp::new_with(cc, plm_store(store)).map_err(|e| e.to_string())?
                }
            };
            // The queue's waker is installed before anything can submit: the
            // MCP server below attaches through the queue at once.
            #[cfg(feature = "automation")]
            app.automation().set_waker(waker);
            #[cfg(not(feature = "automation"))]
            let _ = waker;
            // A document named on the command line — or handed over by the file
            // association on a double click — opens before the first frame, so
            // the window never shows the seed document and then swap it.
            if let Some(path) = launch.open.as_deref() {
                app.open_path_from_command_line(path);
            }
            if let Some(key) = launch.plm_open.clone() {
                app.open_plm_revision_at_start(key);
            }
            app.start_update_check(&cc.egui_ctx);
            app.start_help_download();
            app.start_report_followup(&cc.egui_ctx);
            // The workspace room, started as File > Project workspace starts
            // it; the browser opens when there is a desktop to open it on.
            #[cfg(all(feature = "workspace", feature = "mcp"))]
            if let Some(command_line) = workspace {
                let windowed = has_display();
                let opened = app.start_project_workspace(&cc.egui_ctx, command_line.project, command_line.options, windowed && !command_line.until_stdin_closes);
                if let Err(error) = opened {
                    return Err(format!("--workspace: {error}"));
                }
                if windowed && command_line.until_stdin_closes {
                    close_when_stdin_closes(cc.egui_ctx.clone());
                }
            }
            #[cfg(feature = "mcp")]
            if let Some(launch) = mcp {
                // The app's own diagnostics, not a second reading of the same
                // adapter: the banner a host sees and the Info window a user
                // sees must name the same hardware.
                let adapter = app.diagnostics().adapter_line();
                brep_app::mcp::start(app.automation().clone(), adapter, launch)?;
            }
            Ok(app)
        });
    #[cfg(feature = "mcp")]
    let result = match stream {
        Some(serve) => brep_app::stream::run(serve, create),
        None => brep_app::desktop_loop::run("brep-app", native_options, create),
    };
    #[cfg(not(feature = "mcp"))]
    let result = brep_app::desktop_loop::run("brep-app", native_options, create);
    let result = result.map_err(|e| eframe::Error::AppCreation(e.into()));
    // Saves, exports and the UI's own state (settings, layout, the recovery
    // blob) are written behind the frame; land what is still queued before
    // the process ends. The close path already waited for it (up to its own
    // limit), so this is normally instant; a disk that takes longer still
    // gets a minute before a Save is given up.
    if !brep_app::store::flush_writes(std::time::Duration::from_secs(60)) {
        eprintln!("brep-app: some files were still being written at exit");
    }
    // An update installed from the notice: start it once this window is gone.
    brep_app::update::relaunch_if_installed();
    result
}

#[cfg(target_arch = "wasm32")]
fn main() {}

/// The parent's console, for a GUI-subsystem executable run from a terminal
/// or a script. kernel32 is always linked, so the three calls are declared
/// here rather than taking a Windows API crate for them.
#[cfg(windows)]
mod windows_console {
    use std::ffi::c_void;

    const ATTACH_PARENT_PROCESS: u32 = u32::MAX; // (DWORD)-1
    const STD_OUTPUT_HANDLE: u32 = -11i32 as u32;
    const STD_ERROR_HANDLE: u32 = -12i32 as u32;
    const GENERIC_READ: u32 = 0x8000_0000;
    const GENERIC_WRITE: u32 = 0x4000_0000;
    const FILE_SHARE_READ: u32 = 1;
    const FILE_SHARE_WRITE: u32 = 2;
    const OPEN_EXISTING: u32 = 3;
    const INVALID_HANDLE_VALUE: *mut c_void = -1isize as *mut c_void;

    #[link(name = "kernel32")]
    extern "system" {
        fn AttachConsole(process: u32) -> i32;
        fn GetStdHandle(which: u32) -> *mut c_void;
        fn SetStdHandle(which: u32, handle: *mut c_void) -> i32;
        fn CreateFileW(
            name: *const u16,
            access: u32,
            share: u32,
            security: *mut c_void,
            disposition: u32,
            flags: u32,
            template: *mut c_void,
        ) -> *mut c_void;
    }

    /// Attach to the console of the process that started this one, if it has
    /// one. Output a caller REDIRECTED (a script capturing `--version`) keeps
    /// its pipe: only a stream with no handle is pointed at the console.
    pub fn attach_parent() {
        // SAFETY: plain Win32 calls with valid arguments; a failure is a
        // return value, and every failure leaves the process as it was.
        unsafe {
            if AttachConsole(ATTACH_PARENT_PROCESS) == 0 {
                return; // started from Explorer, the Start menu, a service
            }
            let name: Vec<u16> = "CONOUT$".encode_utf16().chain(Some(0)).collect();
            for which in [STD_OUTPUT_HANDLE, STD_ERROR_HANDLE] {
                let current = GetStdHandle(which);
                if current.is_null() || current == INVALID_HANDLE_VALUE {
                    let console = CreateFileW(
                        name.as_ptr(),
                        GENERIC_READ | GENERIC_WRITE,
                        FILE_SHARE_READ | FILE_SHARE_WRITE,
                        std::ptr::null_mut(),
                        OPEN_EXISTING,
                        0,
                        std::ptr::null_mut(),
                    );
                    if console != INVALID_HANDLE_VALUE {
                        SetStdHandle(which, console);
                    }
                }
            }
        }
    }
}


/// Whether a window can open here: on Linux and the BSDs, an X or Wayland
/// display named in the environment; everywhere else, always.
#[cfg(all(not(target_arch = "wasm32"), feature = "workspace"))]
fn has_display() -> bool {
    if cfg!(any(target_os = "linux", target_os = "freebsd", target_os = "openbsd", target_os = "netbsd", target_os = "dragonfly")) {
        ["DISPLAY", "WAYLAND_DISPLAY"].iter().any(|name| std::env::var_os(name).is_some_and(|v| !v.is_empty()))
    } else {
        true
    }
}

/// Close the window when standard input reaches its end: the program that
/// launched this app (a PLM) closed it or exited.
#[cfg(all(not(target_arch = "wasm32"), feature = "workspace"))]
fn close_when_stdin_closes(ctx: egui::Context) {
    std::thread::spawn(move || {
        let _ = std::io::copy(&mut std::io::stdin().lock(), &mut std::io::sink());
        #[cfg(feature = "workspace")]
        brep_workspace::host::flush_store();
        ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        ctx.request_repaint();
    });
}
