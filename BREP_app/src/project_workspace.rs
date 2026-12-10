//! The project workspace (crate `BREP_workspace`): an infinite canvas of a
//! project's models, drawing views, notes, reviews and CAD agent runs.
//!
//! It is compiled into this binary (feature `workspace`, native only). The
//! workspace is a browser page; this process hosts it, and its CAD is this
//! app. There is one way it starts, reached from two places:
//!
//! - File > Project workspace in the CAD window opens [`Workspace`]'s panel:
//!   choose or create a project, and its room starts on threads of this
//!   process and opens in the browser. Connected to a PLM the row opens the
//!   PLM's Projects page instead, where a project's room runs on the server.
//! - `brep-app --workspace PROJECT [...]` runs this app with PROJECT's room
//!   started the same way. With no display the app runs without a window, on
//!   the stream host, still in this one process; a PLM server runs exactly
//!   that for each of its projects, behind its own proxy.
//!
//! The room drives CAD through this app's own MCP server, started for it here
//! as the Info window's Connect an agent button starts it; an agent on
//! `--mcp` keeps using the same server and session.

/// The workspace lines of `brep-app --help`.
#[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
pub fn usage() -> &'static str {
    brep_workspace::host::USAGE
}

/// A `--workspace` command line: the arguments after the program name, when
/// they start with `--workspace`. Its own arguments are taken; the app then
/// starts as on any launch, with the room started once it exists.
#[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
pub fn command_line(args: &[std::ffi::OsString]) -> Option<Result<brep_workspace::host::CommandLine, String>> {
    match args.first().and_then(|a| a.to_str()) {
        Some("--workspace") => {}
        _ => return None,
    }
    Some(brep_workspace::host::parse_command_line(args[1..].to_vec()).map_err(|e| e.to_string()))
}

/// What File > Project workspace did.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Opened {
    /// Opened the PLM's Projects page at this URL.
    Plm(String),
    /// Opened the project workspace panel (no project chosen yet).
    Panel,
    /// `project`'s room runs in this process and opened in the browser at `url`.
    Room { project: String, url: String },
}

impl Opened {
    /// The automation reply (`project_workspace`).
    pub fn to_json(&self) -> serde_json::Value {
        match self {
            Opened::Plm(url) => serde_json::json!({"opened": "plm", "url": url}),
            Opened::Panel => serde_json::json!({"opened": "panel"}),
            Opened::Room { project, url } => serde_json::json!({"opened": "room", "project": project, "url": url}),
        }
    }
}

/// The project workspace inside the CAD app: its panel and the room it runs.
#[derive(Default)]
pub struct Workspace {
    panel: bool,
    #[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
    state: native::State,
}

impl Workspace {
    /// Show the panel (File > Project workspace with no project named).
    pub fn open_panel(&mut self) {
        self.panel = true;
    }

    /// The running room's project and management link, if one runs.
    pub fn running(&self) -> Option<(String, String)> {
        #[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
        if let Some(room) = &self.state.room {
            return Some((room.project().display().to_string(), room.manager_link().to_owned()));
        }
        None
    }

    /// Start `project`'s room (stopping another project's first) and return
    /// its management link. `link_cad` starts this app's MCP server for it
    /// and links it as the room's CAD.
    #[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
    pub fn start(
        &mut self,
        project: std::path::PathBuf,
        options: brep_workspace::host::Options,
        link_cad: impl FnOnce() -> Result<String, String>,
    ) -> Result<String, String> {
        let project = project.canonicalize().map_err(|e| format!("{}: {e}", project.display()))?;
        if let Some(room) = &self.state.room {
            if room.project() == project {
                return Ok(room.manager_link().to_owned());
            }
            room.stop().map_err(|e| e.to_string())?;
            self.state.retire();
        }
        link_cad().map_err(|error| format!("The workspace cannot use CAD: {error}"))?;
        let room = brep_workspace::host::start(project, options).map_err(|e| e.to_string())?;
        let url = room.manager_link().to_owned();
        self.state.room = Some(room);
        self.state.status.clear();
        Ok(url)
    }

    /// Draw the panel while it is open. Returns a project the person chose to
    /// open; the app starts it (`Self::start`) with its MCP server.
    pub fn show(&mut self, ctx: &egui::Context) -> Option<std::path::PathBuf> {
        if !self.panel {
            return None;
        }
        #[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
        {
            let mut open = true;
            let chosen = self.state.show(ctx, &mut open);
            self.panel = open;
            chosen
        }
        #[cfg(not(all(feature = "workspace", not(target_arch = "wasm32"))))]
        {
            let _ = ctx;
            self.panel = false;
            None
        }
    }

    /// Say why a start failed, in the panel.
    pub fn report(&mut self, message: String) {
        self.panel = true;
        #[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
        {
            self.state.status = message;
        }
        #[cfg(not(all(feature = "workspace", not(target_arch = "wasm32"))))]
        let _ = message;
    }
}

#[cfg(all(feature = "workspace", not(target_arch = "wasm32")))]
mod native {
    use crate::panels::file_explorer::{self, FileExplorer, FileExplorerOptions};
    use crate::store::ModelStore;
    use crate::ui_kit;
    use crate::ui_kit::chrome_parts::FitScreen;
    use std::path::PathBuf;
    use std::time::{Duration, Instant};

    /// The panel's state and the room.
    pub struct State {
        pub room: Option<brep_workspace::host::Workspace>,
        pub status: String,
        root: PathBuf,
        projects: Option<(Instant, Vec<PathBuf>)>,
        name: String,
        network_link: Option<String>,
        /// "Open another folder": the in-app explorer over the desktop files.
        folder: Option<(FileExplorer, Box<dyn ModelStore>)>,
    }

    impl Default for State {
        fn default() -> Self {
            Self {
                room: None,
                status: String::new(),
                root: brep_workspace::host::default_projects_folder(),
                projects: None,
                name: String::new(),
                network_link: None,
                folder: None,
            }
        }
    }

    impl Drop for State {
        fn drop(&mut self) {
            self.retire();
        }
    }

    impl State {
        /// Let the room go. Its threads wind down off this thread: an agent
        /// run may be waiting on this app's frame to answer it.
        pub fn retire(&mut self) {
            self.network_link = None;
            if let Some(room) = self.room.take() {
                std::thread::spawn(move || drop(room));
            }
        }

        fn projects(&mut self) -> &[PathBuf] {
            let stale = self.projects.as_ref().is_none_or(|(at, _)| at.elapsed() > Duration::from_secs(2));
            if stale {
                let _ = std::fs::create_dir_all(&self.root);
                let list = brep_workspace::host::projects(&self.root).unwrap_or_default();
                self.projects = Some((Instant::now(), list));
            }
            &self.projects.as_ref().unwrap().1
        }

        pub fn show(&mut self, ctx: &egui::Context, open: &mut bool) -> Option<PathBuf> {
            let mut chosen = None;
            egui::Window::new("Project workspace")
                .id(egui::Id::new("brep-project-workspace"))
                .open(open)
                .fit_default_width(ctx, 460.0)
                .default_pos(crate::panels::below_chrome(ctx, 400.0, 0.0))
                .show(ctx, |ui| {
                    if self.folder.is_some() {
                        chosen = self.choose_folder(ui);
                        return;
                    }
                    self.running(ui, ctx);
                    ui.add_space(8.0);
                    ui.strong(format!("Projects in {}", self.root.display()));
                    let projects = self.projects().to_vec();
                    egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
                        if projects.is_empty() {
                            ui.weak("No projects yet.");
                        }
                        for project in projects {
                            ui.horizontal(|ui| {
                                let name = project.file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
                                if ui.add(ui_kit::Button::ghost("Open")).clicked() {
                                    chosen = Some(project.clone());
                                }
                                ui.label(name);
                            });
                        }
                    });
                    ui.add_space(8.0);
                    ui.horizontal_wrapped(|ui| {
                        let field = ui_kit::input::text_input(&mut self.name).placeholder("New project name").width(220.0).show(ui);
                        let enter = field.response.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                        let create = ui_kit::button::add_enabled(ui, !self.name.trim().is_empty(), ui_kit::Button::primary("Create project"));
                        if create.clicked() || (enter && !self.name.trim().is_empty()) {
                            match brep_workspace::host::create_project(&self.root, &self.name) {
                                Ok(path) => {
                                    self.name.clear();
                                    self.projects = None;
                                    chosen = Some(path);
                                }
                                Err(error) => self.status = error.to_string(),
                            }
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        if ui.add(ui_kit::Button::new("Open another folder…")).clicked() {
                            let store = crate::store::default_model_store();
                            let _ = store.browser_navigate(&self.root.to_string_lossy());
                            self.folder = Some((FileExplorer::new(), store));
                        }
                        if ui.add(ui_kit::Button::new("Try the bearing plate sample")).clicked() {
                            match brep_workspace::host::install_sample(&self.root) {
                                Ok(path) => {
                                    self.projects = None;
                                    chosen = Some(path);
                                }
                                Err(error) => self.status = error.to_string(),
                            }
                        }
                    });
                    if !self.status.is_empty() {
                        ui.add_space(6.0);
                        ui.colored_label(ui.visuals().warn_fg_color, &self.status);
                    }
                });
            chosen
        }

        /// The running room's row: open, invite, share, stop.
        fn running(&mut self, ui: &mut egui::Ui, ctx: &egui::Context) {
            let Some(room) = &mut self.room else {
                ui.label("Choose a project. Its workspace opens in your browser; this window is its CAD.");
                return;
            };
            let name = room.project().file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_default();
            ui.strong(format!("{name} is open in your browser"));
            let mut stop = false;
            ui.horizontal_wrapped(|ui| {
                if ui.add(ui_kit::Button::primary("Open in browser")).clicked() {
                    ctx.open_url(egui::OpenUrl::new_tab(room.manager_link()));
                }
                if ui.add(ui_kit::Button::new("Copy invitation link")).clicked() {
                    ctx.copy_text(room.invitation_link().to_owned());
                    self.status = "Invitation link copied.".into();
                }
                if self.network_link.is_none() && ui.add(ui_kit::Button::new("Share on network")).clicked() {
                    match room.share_on_network() {
                        Ok(link) => self.network_link = Some(link),
                        Err(error) => self.status = error.to_string(),
                    }
                }
                if ui.add(ui_kit::Button::danger("Stop")).clicked() {
                    match room.stop() {
                        Ok(()) => stop = true,
                        Err(error) => self.status = error.to_string(),
                    }
                }
            });
            if let Some(link) = &self.network_link {
                ui.horizontal_wrapped(|ui| {
                    ui.weak("On the network:");
                    if ui.add(ui_kit::Button::ghost("Copy")).clicked() {
                        ctx.copy_text(link.clone());
                    }
                    ui.weak(link);
                });
            }
            if stop {
                self.retire();
                self.status.clear();
            }
        }

        /// The in-app explorer, choosing a project folder.
        fn choose_folder(&mut self, ui: &mut egui::Ui) -> Option<PathBuf> {
            let (explorer, store) = self.folder.as_mut()?;
            let store = store.local_files().unwrap_or(store.as_ref());
            let folder = PathBuf::from(store.browser_location());
            let mut chosen = None;
            let mut cancel = false;
            file_explorer::dialog_body(ui, |ui| {
                ui.heading("Open project folder");
                file_explorer::dialog_footer(ui, "workspace:folder", |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.label(format!("Folder: {}", folder.display()));
                        if ui.add(ui_kit::Button::primary("Open this folder")).clicked() {
                            chosen = Some(folder.clone());
                        }
                        if ui.add(ui_kit::Button::new("Cancel")).clicked() {
                            cancel = true;
                        }
                    });
                });
                let options = FileExplorerOptions {
                    hit_prefix: "workspace:folder",
                    empty_label: "(this folder is empty)",
                    row_icon: "\u{1F5CE}",
                    current: None,
                    allow_delete: false,
                    allow_import: false,
                    import_label: "",
                    import_hit: "workspace:folder:upload",
                    show_cancel: false,
                    confirm_label: None,
                    extensions: &[],
                };
                explorer.show_store(ui, store, options);
            });
            if chosen.is_some() || cancel || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.folder = None;
            }
            chosen
        }
    }
}

/// This app as the workspace's CAD ([`brep_workspace::host::CadHost`]): its
/// own MCP server, started when it is not running (the Info window's Connect
/// an agent button does the same), and its window stream: the stream host's
/// when it runs windowless ([`offer_stream`]), else this window's own
/// (`crate::stream::mirror`, started on first use).
#[cfg(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32")))]
struct AppCad {
    queue: std::sync::Arc<crate::automation::queue::AutomationQueue>,
    adapter: String,
    /// The window's context: its stream is started on it when first asked for.
    ctx: egui::Context,
}

/// The windowless app's stream host (`--workspace` with no display).
#[cfg(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32")))]
static STREAM: std::sync::OnceLock<brep_workspace::host::StreamEndpoint> = std::sync::OnceLock::new();

/// Tell the workspace where this app's window stream answers, so the room's
/// editors who open CAD in a browser see this app.
#[cfg(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32")))]
pub fn offer_stream(addr: std::net::SocketAddr, token: String) {
    let _ = STREAM.set(brep_workspace::host::StreamEndpoint { addr, token });
}

#[cfg(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32")))]
impl brep_workspace::host::CadHost for AppCad {
    fn mcp(&self) -> Result<brep_workspace::host::McpEndpoint, Box<dyn std::error::Error>> {
        let url = mcp_url(self.queue.clone(), self.adapter.clone())?;
        let port = mcp_port(&url).ok_or_else(|| format!("its MCP server's address {url} has no port"))?;
        let token = brep_mcp_core::http::Credential::load_or_create()?.token().to_owned();
        Ok(brep_workspace::host::McpEndpoint::local(port, token))
    }

    fn stream(&self) -> Result<brep_workspace::host::StreamEndpoint, Box<dyn std::error::Error>> {
        if let Some(stream) = STREAM.get() {
            return Ok(stream.clone());
        }
        let (addr, token) = crate::stream::mirror::start(&self.ctx)?;
        Ok(brep_workspace::host::StreamEndpoint { addr, token })
    }
}

/// Start this window's MCP server if it is not running; its URL.
#[cfg(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32")))]
fn mcp_url(
    queue: std::sync::Arc<crate::automation::queue::AutomationQueue>,
    adapter: String,
) -> Result<String, String> {
    use crate::mcp::Status;
    if let Status::Stopped { .. } = crate::mcp::status() {
        crate::mcp::start_from_window(queue, adapter)?;
    }
    match crate::mcp::status() {
        Status::Running { url, .. } | Status::Starting { url, .. } => Ok(url),
        Status::Stopped { error } => Err(error.unwrap_or_else(|| "its MCP server is not running".into())),
    }
}

/// Make this app the workspace's CAD, its MCP server started. Returns the
/// server's URL.
#[cfg(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32")))]
pub fn link_cad_window(
    queue: std::sync::Arc<crate::automation::queue::AutomationQueue>,
    adapter: String,
    ctx: egui::Context,
) -> Result<String, String> {
    use brep_workspace::host::CadHost;
    let cad = AppCad { queue, adapter, ctx };
    let endpoint = cad.mcp().map_err(|e| e.to_string())?;
    brep_workspace::host::install_cad(std::sync::Arc::new(cad));
    Ok(endpoint.url)
}

/// The port of an MCP server URL (`http://127.0.0.1:8765/mcp`).
#[cfg_attr(not(all(feature = "workspace", feature = "mcp", not(target_arch = "wasm32"))), allow(dead_code))]
fn mcp_port(url: &str) -> Option<u16> {
    let authority = url.split_once("://")?.1.split('/').next()?;
    authority.rsplit_once(':')?.1.parse().ok()
}

