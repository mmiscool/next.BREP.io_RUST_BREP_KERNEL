//! The library half of the Insert component modal: pick a part from KiCad's
//! libraries (fetched on demand) or from the installed KiCad libraries, and
//! it arrives as one component with its symbol, footprint and 3D model.
//!
//! The file dialog's Source dropdown chooses this over the document list
//! (`file.rs` `show_insert_component`); this panel draws the browse → review
//! steps and hands back a [`Picked`] part document, which the dialog inserts
//! through the one insert flow. The fetching, the cache and the chain are
//! [`crate::part_library::kicad_online`]; nothing here touches the network
//! directly.
//!
//! Search matches part NAMES only (`Library:Name`): there is no hosted index,
//! and descriptions are inside the files. Online, a search covers the
//! libraries listed so far; "Search all libraries" lists the rest once per tag.

use crate::panels::kicad_import::{FootprintChoice, KicadPart};
use crate::part_library::kicad_online::{
    self as online, Job, Library, Poll, Settings, SourceKind, SymbolLibrary,
};
use crate::store::ModelStore;
use brep_ecad_core::kicad::FootprintLink;
use eframe::egui;
use std::collections::HashMap;
use std::rc::Rc;

/// A part ready to insert.
pub struct Picked {
    /// The part document's JSON.
    pub document: String,
    /// The component's name: the symbol's.
    pub display: String,
    /// What the component names as its source ([`online::source_key`]).
    pub source_key: String,
    pub summary: String,
}

/// What a symbol pick found before the chain runs.
enum Read {
    /// The symbol names its footprint: the whole chain ran.
    Part(KicadPart),
    /// A generic symbol: these filters choose its footprint.
    Generic(Vec<String>),
}

enum Running {
    Libraries(Job<Vec<SymbolLibrary>>),
    Symbols(SymbolLibrary, Job<Result<Vec<String>, String>>),
    ListAll(Job<()>),
    Symbol(SymbolLibrary, String, Job<Result<Read, String>>),
    Footprints(SymbolLibrary, String, Job<Vec<(String, String)>>),
    Part(SymbolLibrary, String, Job<Result<KicadPart, String>>),
}

impl Running {
    /// `Ok` when the job finished, else what it is doing.
    fn poll(&mut self, library: &Library, now: f64) -> Result<Finished, String> {
        macro_rules! step {
            ($job:expr, $done:expr) => {
                match $job.poll(library, now) {
                    Poll::Pending { fetched, queued, current } => Err(match current {
                        Some(current) => format!("fetching {current} ({fetched} done, {queued} to go)"),
                        None => format!("{fetched} fetched, {queued} to go"),
                    }),
                    Poll::Done(result) => Ok($done(result)),
                }
            };
        }
        match self {
            Running::Libraries(job) => step!(job, Finished::Libraries),
            Running::Symbols(lib, job) => {
                let lib = lib.clone();
                step!(job, |r: Result<_, String>| Finished::Symbols(lib, r.and_then(|r| r)))
            }
            Running::ListAll(job) => step!(job, Finished::ListAll),
            Running::Symbol(lib, name, job) => {
                let (lib, name) = (lib.clone(), name.clone());
                step!(job, |r: Result<_, String>| Finished::Symbol(lib, name, r.and_then(|r| r)))
            }
            Running::Footprints(lib, name, job) => {
                let (lib, name) = (lib.clone(), name.clone());
                step!(job, |r| Finished::Footprints(lib, name, r))
            }
            Running::Part(lib, name, job) => {
                let (lib, name) = (lib.clone(), name.clone());
                step!(job, |r: Result<_, String>| Finished::Part(lib, name, r.and_then(|r| r)))
            }
        }
    }
}

enum Finished {
    Libraries(Result<Vec<SymbolLibrary>, String>),
    Symbols(SymbolLibrary, Result<Vec<String>, String>),
    ListAll(Result<(), String>),
    Symbol(SymbolLibrary, String, Result<Read, String>),
    Footprints(SymbolLibrary, String, Result<Vec<(String, String)>, String>),
    Part(SymbolLibrary, String, Result<KicadPart, String>),
}

enum Stage {
    Browse,
    ChooseFootprint { lib: SymbolLibrary, name: String, choices: Vec<(String, String)> },
    /// The model's STEP is being parsed off the UI thread (the desktop).
    Parsing { lib: SymbolLibrary, name: String, rx: std::sync::mpsc::Receiver<KicadPart> },
    Review { lib: SymbolLibrary, name: String, part: KicadPart },
}

/// The picker's state, kept while the modal is open on a library source.
pub struct LibraryPicker {
    kind: SourceKind,
    settings: Settings,
    library: Option<Rc<Library>>,
    query: String,
    libraries: Option<Vec<SymbolLibrary>>,
    open: Option<SymbolLibrary>,
    symbols: Option<Vec<String>>,
    stage: Stage,
    running: Option<Running>,
    progress: String,
    status: String,
    error: Option<String>,
    pub hits: HashMap<String, egui::Rect>,
}

/// How many rows a list shows before it says how many more there are.
const ROW_LIMIT: usize = 200;

impl LibraryPicker {
    pub fn new(kind: SourceKind, store: &dyn ModelStore) -> Self {
        Self {
            kind,
            settings: Settings::load(store),
            library: None,
            query: String::new(),
            libraries: None,
            open: None,
            symbols: None,
            stage: Stage::Browse,
            running: None,
            progress: String::new(),
            status: String::new(),
            error: None,
            hits: HashMap::new(),
        }
    }

    pub fn kind(&self) -> SourceKind {
        self.kind
    }

    /// Whether this picker still matches the store's settings; a changed tag
    /// or server starts a fresh picker.
    pub fn current(&self, kind: SourceKind, store: &dyn ModelStore) -> bool {
        self.kind == kind && (kind == SourceKind::Installed || self.settings == Settings::load(store))
    }

    /// The machine-readable state, for `ecad.part_library_state`.
    pub fn state_json(&self) -> serde_json::Value {
        let stage = match &self.stage {
            Stage::Browse => "browse",
            Stage::ChooseFootprint { .. } => "footprint",
            Stage::Parsing { .. } => "parsing",
            Stage::Review { .. } => "review",
        };
        let review = match &self.stage {
            Stage::Review { part, lib, name } => {
                let origins = self.library.as_ref().map(|library| online::piece_origins(library, lib, name, part)).unwrap_or_default();
                let pieces = |installed: bool| origins.iter().filter(|(_, i)| *i == installed).map(|(p, _)| *p).collect::<Vec<_>>();
                serde_json::json!({
                "symbol": part.symbol.as_ref().map(|s| s.library_id.clone()),
                "footprint": part.footprint.as_ref().map(|f| f.name.clone()),
                "pads": part.footprint.as_ref().map_or(0, |f| f.pads.len()),
                "model": part.model.as_ref().map(|m| m.step_file.clone()),
                "notes": part.notes,
                "fromInstall": pieces(true),
                "downloaded": pieces(false),
            })
            }
            _ => serde_json::Value::Null,
        };
        serde_json::json!({
            "source": match self.kind { SourceKind::Online => "kicad-online", SourceKind::Installed => "kicad-installed" },
            "tag": self.settings.tag,
            "stage": stage,
            "busy": self.running.is_some(),
            "progress": self.progress,
            "libraries": self.libraries.as_ref().map(Vec::len),
            "library": self.open.as_ref().map(|l| l.name.clone()),
            "symbols": self.symbols.as_ref().map(Vec::len),
            "error": self.error,
            "status": self.status,
            "review": review,
        })
    }

    fn library(&mut self, store: &dyn ModelStore) -> Rc<Library> {
        if let Some(library) = &self.library {
            return library.clone();
        }
        let library = Rc::new(match self.kind {
            #[cfg(not(target_arch = "wasm32"))]
            SourceKind::Online => {
                // The installed library's files before a download (owner 2026-12-08).
                let installed = Library::installed(store);
                Library::online(&self.settings, Some(online::cache_dir(store, &self.settings.tag)))
                    .installed_first(&installed.symbols, &installed.folders)
            }
            #[cfg(target_arch = "wasm32")]
            SourceKind::Online => Library::online(&self.settings, None),
            #[cfg(not(target_arch = "wasm32"))]
            SourceKind::Installed => Library::installed(store),
            #[cfg(target_arch = "wasm32")]
            SourceKind::Installed => {
                let _ = store;
                Library::online(&self.settings, None)
            }
        });
        self.library = Some(library.clone());
        library
    }

    fn start(&mut self, running: Running) {
        self.error = None;
        self.running = Some(running);
    }

    /// Advance a running job; returns whether one is still running.
    fn pump(&mut self, ctx: &egui::Context, store: &dyn ModelStore) -> bool {
        let library = self.library(store);
        let now = ctx.input(|i| i.time);
        if let Some(running) = &mut self.running {
            match running.poll(&library, now) {
                Err(progress) => {
                    self.progress = progress;
                    ctx.request_repaint_after(std::time::Duration::from_millis(50));
                    return true;
                }
                Ok(finished) => {
                    self.running = None;
                    self.progress.clear();
                    self.finish(finished, &library);
                }
            }
        }
        if let Stage::Parsing { rx, .. } = &self.stage {
            match rx.try_recv() {
                Ok(part) => {
                    let Stage::Parsing { lib, name, .. } = std::mem::replace(&mut self.stage, Stage::Browse) else {
                        unreachable!()
                    };
                    self.status.clear();
            self.stage = Stage::Review { lib, name, part };
                }
                Err(std::sync::mpsc::TryRecvError::Empty) => {
                    ctx.request_repaint_after(std::time::Duration::from_millis(50));
                    return true;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                    self.stage = Stage::Browse;
                    self.error = Some("reading the 3D model stopped".into());
                }
            }
        }
        false
    }

    fn finish(&mut self, finished: Finished, library: &Library) {
        match finished {
            Finished::Libraries(Ok(libraries)) => {
                self.status = if libraries.is_empty() {
                    format!("no symbol libraries found in {}", library.symbols.path)
                } else {
                    String::new()
                };
                self.libraries = Some(libraries);
            }
            Finished::Symbols(lib, Ok(symbols)) => {
                self.open = Some(lib);
                self.symbols = Some(symbols);
            }
            Finished::ListAll(Ok(())) => self.status = "every library is listed; the search covers them all".into(),
            Finished::Symbol(lib, name, Ok(Read::Part(part))) => self.parse(lib, name, part),
            Finished::Symbol(lib, name, Ok(Read::Generic(filters))) => {
                let job_filters = filters.clone();
                self.status = format!(
                    "{}:{name} names no footprint; choose one its filters ({}) match",
                    lib.name,
                    if filters.is_empty() { "none".into() } else { filters.join(", ") }
                );
                self.start(Running::Footprints(
                    lib,
                    name,
                    Job::new(move |library: &Library| online::footprint_choices(library, &job_filters)),
                ));
            }
            Finished::Footprints(lib, name, Ok(choices)) => self.stage = Stage::ChooseFootprint { lib, name, choices },
            Finished::Part(lib, name, Ok(part)) => self.parse(lib, name, part),
            Finished::Libraries(Err(e))
            | Finished::Symbols(_, Err(e))
            | Finished::ListAll(Err(e))
            | Finished::Symbol(_, _, Err(e))
            | Finished::Footprints(_, _, Err(e))
            | Finished::Part(_, _, Err(e)) => self.error = Some(e),
        }
    }

    /// Parse the model's STEP: on a worker on the desktop (half a second for
    /// a real SOIC-8), here and now in the browser.
    fn parse(&mut self, lib: SymbolLibrary, name: String, part: KicadPart) {
        if part.step.is_none() {
            self.status.clear();
            self.stage = Stage::Review { lib, name, part };
            return;
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let (tx, rx) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                let _ = tx.send(part.parsed());
            });
            self.stage = Stage::Parsing { lib, name, rx };
        }
        #[cfg(target_arch = "wasm32")]
        {
            self.status.clear();
            self.stage = Stage::Review { lib, name, part: part.parsed() };
        }
    }

    fn pick_symbol(&mut self, lib: SymbolLibrary, name: String) {
        let (job_lib, job_name) = (lib.clone(), name.clone());
        self.status = format!("reading {}:{name}", lib.name);
        self.start(Running::Symbol(
            lib,
            name,
            Job::new(move |library: &Library| {
                let (symbol, warnings) = online::read_symbol(library, &job_lib, &job_name)?;
                if let FootprintLink::Chosen { filters } = online::footprint_link(&symbol) {
                    return Ok(Read::Generic(filters));
                }
                let mut part = crate::panels::kicad_import::part_from_symbol(
                    symbol,
                    &FootprintChoice::Named,
                    &library.folders,
                    library,
                );
                part.notes.splice(0..0, warnings);
                Ok(Read::Part(part))
            }),
        ));
    }

    fn pick_footprint(&mut self, lib: SymbolLibrary, name: String, choice: FootprintChoice) {
        let (job_lib, job_name) = (lib.clone(), name.clone());
        self.stage = Stage::Browse;
        self.start(Running::Part(
            lib,
            name,
            Job::new(move |library: &Library| online::resolve_part(library, &job_lib, &job_name, &choice)),
        ));
    }

    fn hit(&mut self, key: impl Into<String>, response: &egui::Response) {
        self.hits.insert(key.into(), response.rect);
    }

    /// Draw the picker; returns a part when the user pressed Insert.
    pub fn show(&mut self, ui: &mut egui::Ui, store: &dyn ModelStore) -> Option<Picked> {
        self.hits.clear();
        let busy = self.pump(ui.ctx(), store);
        let library = self.library(store);
        if self.libraries.is_none() && self.running.is_none() && self.error.is_none() {
            self.start(Running::Libraries(Job::new(online::symbol_libraries)));
        }

        // Where the parts come from, and their license, always in view.
        ui.horizontal_wrapped(|ui| {
            ui.weak(online::LICENSE_LINE);
            let link = ui.hyperlink_to("license", online::LICENSE_URL);
            self.hit("insert:kicad:license", &link);
        });
        match self.kind {
            SourceKind::Online => {
                ui.horizontal_wrapped(|ui| {
                    ui.weak(format!("Fetched from KiCad's GitLab at {} when you pick a part.", self.settings.tag));
                    #[cfg(not(target_arch = "wasm32"))]
                    {
                        ui.weak(format!("Cache: {}", online::cache_dir(store, &self.settings.tag).display()));
                        let clear = ui.small_button("Clear cache");
                        self.hit("insert:kicad:clear-cache", &clear);
                        if clear.clicked() {
                            match online::clear_cache(store) {
                                Ok(message) => self.status = message,
                                Err(error) => self.error = Some(error),
                            }
                            self.library = None;
                            self.libraries = None;
                            self.open = None;
                            self.symbols = None;
                            self.running = None;
                        }
                    }
                });
            }
            SourceKind::Installed => {
                ui.weak(format!("Your installed KiCad libraries: {}", library.symbols.path));
            }
        }
        ui.add_space(4.0);

        let mut picked = None;
        if let Some(error) = self.error.clone() {
            ui.colored_label(ui.visuals().warn_fg_color, &error);
            let retry = ui.button("Try again");
            self.hit("insert:kicad:retry", &retry);
            if retry.clicked() {
                self.error = None;
                if self.libraries.is_none() {
                    self.start(Running::Libraries(Job::new(online::symbol_libraries)));
                }
            }
        }
        if busy || self.running.is_some() {
            ui.horizontal(|ui| {
                ui.spinner();
                let doing = if self.status.is_empty() { "working".to_owned() } else { self.status.clone() };
                ui.weak(if self.progress.is_empty() { format!("{doing}…") } else { format!("{doing}: {}", self.progress) });
                let stop = ui.small_button("Stop");
                self.hit("insert:kicad:stop", &stop);
                if stop.clicked() {
                    self.running = None;
                    self.stage = Stage::Browse;
                    self.status = "stopped".into();
                }
            });
        } else if !self.status.is_empty() {
            ui.weak(&self.status);
        }

        match std::mem::replace(&mut self.stage, Stage::Browse) {
            Stage::Browse => self.show_browse(ui, &library),
            Stage::ChooseFootprint { lib, name, choices } => self.show_footprints(ui, lib, name, choices),
            parsing @ Stage::Parsing { .. } => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.weak("reading the 3D model…");
                });
                self.stage = parsing;
            }
            Stage::Review { lib, name, part } => picked = self.show_review(ui, &library, lib, name, part),
        }
        picked
    }

    fn search_field(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("Search by part name");
            let field = crate::form::text_input(ui, &mut self.query, ui.available_width().min(320.0));
            self.hit("insert:kicad:search", &field);
        });
    }

    fn show_browse(&mut self, ui: &mut egui::Ui, library: &Library) {
        self.search_field(ui);
        let Some(libraries) = self.libraries.clone() else { return };
        let query = self.query.trim().to_lowercase();
        if let Some(open) = self.open.clone() {
            ui.horizontal(|ui| {
                let back = ui.small_button("\u{2039} Libraries");
                self.hit("insert:kicad:back", &back);
                ui.strong(&open.name);
                if back.clicked() {
                    self.open = None;
                    self.symbols = None;
                }
            });
            let symbols = self.symbols.clone().unwrap_or_default();
            let shown: Vec<&String> = symbols.iter().filter(|name| query.is_empty() || name.to_lowercase().contains(&query)).collect();
            self.rows(ui, "symbols", shown.len(), |picker, ui, start, end| {
                for name in &shown[start..end] {
                    let row = row(ui, name.as_str());
                    picker.hit(format!("insert:kicad:symbol:{}:{name}", open.name), &row);
                    if row.clicked() {
                        picker.pick_symbol(open.clone(), (*name).clone());
                    }
                }
            });
            return;
        }
        // The libraries whose name matches, then (when searching) the symbols
        // of every library listed so far.
        let matching: Vec<&SymbolLibrary> = libraries.iter().filter(|l| query.is_empty() || l.name.to_lowercase().contains(&query)).collect();
        if !query.is_empty() {
            let (hits, total) = online::search(library, &libraries, &self.query, ROW_LIMIT);
            let (listed, of) = online::listed_count(library, &libraries);
            ui.horizontal_wrapped(|ui| {
                ui.weak(format!("{total} part{} in {listed} of {of} libraries listed", if total == 1 { "" } else { "s" }));
                if listed < of && self.kind == SourceKind::Online {
                    let all = ui.small_button("Search all libraries");
                    self.hit("insert:kicad:search-all", &all);
                    if all.clicked() {
                        self.status = format!("listing {} libraries, once for {}", of - listed, self.settings.tag);
                        let job_libraries = libraries.clone();
                        self.start(Running::ListAll(Job::new(move |library: &Library| online::list_all(library, &job_libraries))));
                    }
                }
            });
            for (lib, name) in hits {
                let row = row(ui, &format!("{lib}:{name}"));
                self.hit(format!("insert:kicad:symbol:{lib}:{name}"), &row);
                if row.clicked() {
                    if let Some(found) = libraries.iter().find(|l| l.name == lib) {
                        self.pick_symbol(found.clone(), name);
                    }
                }
            }
            ui.add_space(4.0);
        }
        ui.weak(format!("Libraries ({})", matching.len()));
        self.rows(ui, "libraries", matching.len(), |picker, ui, start, end| {
            for lib in &matching[start..end] {
                let row = row(ui, &format!("{}/", lib.name));
                picker.hit(format!("insert:kicad:lib:{}", lib.name), &row);
                if row.clicked() {
                    let job_lib = (*lib).clone();
                    picker.status = format!("listing {}", lib.name);
                    picker.start(Running::Symbols(
                        (*lib).clone(),
                        Job::new(move |library: &Library| online::library_symbols(library, &job_lib)),
                    ));
                }
            }
        });
    }

    /// A scrolling list of `count` rows, at most [`ROW_LIMIT`].
    fn rows(&mut self, ui: &mut egui::Ui, salt: &str, count: usize, mut body: impl FnMut(&mut Self, &mut egui::Ui, usize, usize)) {
        let shown = count.min(ROW_LIMIT);
        egui::ScrollArea::vertical().id_salt(("part-library", salt)).max_height(ui.available_height().max(120.0) - 8.0).show(ui, |ui| {
            crate::theme::data_rows(ui);
            body(self, ui, 0, shown);
            if count > shown {
                ui.weak(format!("{} more: narrow the search", count - shown));
            }
        });
    }

    fn show_footprints(&mut self, ui: &mut egui::Ui, lib: SymbolLibrary, name: String, choices: Vec<(String, String)>) {
        ui.strong(format!("Footprint for {}:{name}", lib.name));
        self.search_field(ui);
        let query = self.query.trim().to_lowercase();
        let shown: Vec<&(String, String)> = choices
            .iter()
            .filter(|(l, n)| query.is_empty() || format!("{l}:{n}").to_lowercase().contains(&query))
            .collect();
        let mut chosen = None;
        ui.horizontal(|ui| {
            let none = ui.small_button("No footprint");
            self.hit("insert:kicad:no-footprint", &none);
            if none.clicked() {
                chosen = Some(FootprintChoice::Skip);
            }
            let back = ui.small_button("Back");
            self.hit("insert:kicad:back", &back);
            if back.clicked() {
                chosen = Some(FootprintChoice::Named);
            }
        });
        if shown.is_empty() {
            ui.weak("no footprint matches");
        }
        self.rows(ui, "footprints", shown.len(), |picker, ui, start, end| {
            for (l, n) in &shown[start..end] {
                let row = row(ui, &format!("{l}:{n}"));
                picker.hit(format!("insert:kicad:footprint:{l}:{n}"), &row);
                if row.clicked() {
                    chosen = Some(FootprintChoice::Chosen(l.clone(), n.clone()));
                }
            }
        });
        match chosen {
            // Back: to the symbol list.
            Some(FootprintChoice::Named) => self.stage = Stage::Browse,
            Some(choice) => {
                self.query.clear();
                self.pick_footprint(lib, name, choice);
            }
            None => self.stage = Stage::ChooseFootprint { lib, name, choices },
        }
    }

    fn show_review(&mut self, ui: &mut egui::Ui, library: &Library, lib: SymbolLibrary, name: String, part: KicadPart) -> Option<Picked> {
        let id = format!("{}:{name}", lib.name);
        ui.strong(&id);
        if let Some(description) = part.symbol.as_ref().map(|s| s.description.clone()).filter(|d| !d.is_empty()) {
            ui.label(description);
        }
        match &part.footprint {
            Some(footprint) => ui.label(format!("Footprint {} ({} pads)", footprint.name, footprint.pads.len())),
            None => ui.label("No footprint"),
        };
        match &part.model {
            Some(model) => ui.label(format!("3D model {}", model.step_file.rsplit(['/', '\\']).next().unwrap_or(&model.step_file))),
            None => ui.label("No 3D model"),
        };
        for note in &part.notes {
            ui.weak(note);
        }
        let origins = online::piece_origins(library, &lib, &name, &part);
        if !origins.is_empty() {
            // Which pieces the installed KiCad library gave, and which were
            // downloaded (owner 2026-12-08: the install first).
            ui.label(online::piece_origins_line(&origins));
        }
        ui.weak(online::source_note(library, &part));
        let mut picked = None;
        let mut back = false;
        ui.horizontal(|ui| {
            let insert = ui.button("Insert");
            self.hit("insert:kicad:insert", &insert);
            let go_back = ui.button("Back");
            self.hit("insert:kicad:back", &go_back);
            if insert.clicked() {
                match online::part_document(library, &part) {
                    Ok((document, imported)) => {
                        picked = Some(Picked {
                            document,
                            display: name.clone(),
                            source_key: online::source_key(library, &id),
                            summary: imported.summary,
                        });
                    }
                    Err(error) => self.error = Some(format!("{id} could not be made into a part: {error}")),
                }
            }
            back = go_back.clicked();
        });
        if !back && picked.is_none() {
            self.stage = Stage::Review { lib, name, part };
        }
        picked
    }
}

/// One list row: the whole width clickable, the name at the left.
fn row(ui: &mut egui::Ui, label: &str) -> egui::Response {
    ui.with_layout(egui::Layout::top_down_justified(egui::Align::LEFT), |ui| ui.selectable_label(false, label)).inner
}
