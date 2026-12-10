//! KiCad's official libraries, one part at a time, as a source for Add
//! component; and the user's installed KiCad libraries through the same code.
//!
//! # What is fetched, and from where
//!
//! KiCad keeps its libraries in three GitLab projects under
//! `gitlab.com/kicad/libraries`: `kicad-symbols`, `kicad-footprints` and
//! `kicad-packages3D`. When the user picks a part, the app fetches only what
//! that part needs from KiCad's own server, at the release tag the settings
//! name ([`DEFAULT_TAG`]): the symbol's file (and the files of the symbols it
//! `extends`), the footprint it names, and that footprint's `.step`. It also
//! fetches the folder listings that make the library browsable. Nothing is
//! bundled with the app, mirrored, or relayed through our servers.
//!
//! The files are read through GitLab's REST API
//! (`/api/v4/projects/<id>/repository/files/<path>/raw?ref=<tag>` and
//! `/repository/tree`), not the `/-/raw/` web URLs: the API answers a browser's
//! cross-origin request (`access-control-allow-origin: *`), so the web build
//! fetches the same files the desktop does, straight from GitLab.
//!
//! A request carries the part's path and the tag, and nothing else: no user,
//! document, project, PLM identity or machine id; a plain client name as the
//! desktop's User-Agent; in the browser no cookies and no Referer
//! (`net::Request::anonymous`).
//!
//! # One chain, fetched lazily
//!
//! The import chain (`kicad_import::part_from_symbol` → `import_part`) reads
//! through the [`KicadFiles`] trait. A [`Library`] is that trait over a
//! library that is not all here yet: a read of a file that is not cached
//! returns `None` and records what was missing. A [`Job`] runs a step of the
//! chain, fetches what the step missed, and runs it again until nothing is
//! missing. So the chain is not changed at all: it reads a KiCad library laid
//! out like an install, and the library fills in under it. The same step over
//! an installed library ([`Library::installed`]) reads the disk and never
//! misses.
//!
//! # The cache
//!
//! What a user fetched is kept for that user, in
//! `<app config>/kicad-library/on-demand/<tag>/` laid out like a KiCad install
//! (`symbols/`, `footprints/`, `3dmodels/`), with the listings beside it under
//! `.listings/`. A tag never changes, so a cached file is never fetched again.
//! [`clear_cache`] removes it all (the picker's and Settings' Clear cache).
//! The web build keeps the cache in memory, for the page's life.
//!
//! # The installed library first
//!
//! On the desktop, when the user has KiCad's libraries installed, a file the
//! installed library holds at the same place is read from the disk and never
//! downloaded: every 3D model, and any footprint or symbol file laid out the
//! same way ([`Library::installed_first`], owner 2026-12-08). A footprint or
//! model folder the install holds is listed from the disk too. The symbol
//! folders are always listed from the tag, since an install before KiCad 10
//! keeps one file per library rather than one per symbol. The review says which
//! pieces came from the install and which were downloaded ([`piece_origins`]),
//! and a part's `Source` names each file that came from the install by its
//! path on the disk.
//!
//! The install is the one the KiCad import finds ([`Library::installed`]): the
//! folders the user last chose, else KiCad's own variables
//! (`KICAD10_FOOTPRINT_DIR`, `KICAD10_3DMODEL_DIR`, `KICAD10_SYMBOL_DIR`, then
//! the same for 9 down to 6), else the platform's install folder:
//! `/usr/share/kicad`, `/usr/local/share/kicad` or the Flatpak's on Linux,
//! the newest version folder under `C:\Program Files\KiCad` (`10.0`, then
//! `9.0`, then older) with `share\kicad` inside on Windows, and
//! `/Applications/KiCad/KiCad.app/Contents/SharedSupport` on macOS. The web
//! build has no install to read and downloads as before.
//!
//! # License
//!
//! The libraries are CC-BY-SA 4.0 with the KiCad libraries exception
//! ([`LICENSE_LINE`], [`LICENSE_URL`]). A part made from them carries its
//! source and that note in its part attributes (`Source`, `License`).

use crate::net;
use crate::panels::kicad_import::{self, Folder, FootprintChoice, KicadFiles, KicadLibrary, KicadPart};
use crate::store::ModelStore;
use brep_ecad_core::kicad::{self, FootprintLink};
use brep_ecad_core::Symbol;
use serde_json::{json, Value};
use std::cell::RefCell;
use std::collections::{BTreeSet, HashMap, VecDeque};
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::{Arc, Mutex};

/// The release the online source reads unless the settings name another: the
/// newest stable tag of the three repositories on 2026-12-06. KiCad 10 keeps
/// one file per symbol (`<library>.kicad_symdir/<symbol>.kicad_sym`), so a
/// part is one small fetch. A 9.x tag still works, one whole library file at
/// a time.
pub const DEFAULT_TAG: &str = "10.0.8";
/// GitLab's REST API, where the three projects live.
pub const DEFAULT_SERVER: &str = "https://gitlab.com/api/v4";
/// The group the three projects are in.
pub const PROJECT_GROUP: &str = "kicad/libraries";
/// The desktop's User-Agent: a plain client name, nothing about the user.
pub const USER_AGENT: &str = "BREP-part-import";
/// What the picker, About and a fetched part say about the license.
pub const LICENSE_LINE: &str = "Parts from the KiCad libraries, CC-BY-SA 4.0 with the KiCad exception";
pub const LICENSE_URL: &str = "https://www.kicad.org/libraries/license/";
/// The model store record holding the source settings ([`Settings`]).
pub const SETTINGS_KEY: &str = crate::store::PART_LIBRARY_KEY;
/// The shortest gap between two requests: at most four a second, well under
/// GitLab's 500 a minute for an unauthenticated client.
pub const REQUEST_GAP_SECONDS: f64 = 0.25;
/// A step that keeps missing new files after this many fetch rounds is
/// stopped: a chain is symbol, parents, footprint, model, so a real part
/// settles in a handful.
const MAX_ROUNDS: usize = 48;

// ============================================================================
// The three repositories
// ============================================================================

/// One of KiCad's three library repositories.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Repo {
    Symbols,
    Footprints,
    Models,
}

impl Repo {
    pub const ALL: [Repo; 3] = [Repo::Symbols, Repo::Footprints, Repo::Models];

    /// The GitLab project's name.
    pub fn project(self) -> &'static str {
        match self {
            Repo::Symbols => "kicad-symbols",
            Repo::Footprints => "kicad-footprints",
            Repo::Models => "kicad-packages3D",
        }
    }

    /// The folder a KiCad install keeps this repository's files in.
    pub fn folder(self) -> &'static str {
        match self {
            Repo::Symbols => "symbols",
            Repo::Footprints => "footprints",
            Repo::Models => "3dmodels",
        }
    }

    fn of_folder(folder: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|repo| repo.folder() == folder)
    }
}

// ============================================================================
// Settings
// ============================================================================

/// Which release the online source reads, and from which server.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Settings {
    pub tag: String,
    /// GitLab's API root. A `file://` folder holding `<project>/<path>` stands
    /// in for it in the tests (recorded fixtures, no network).
    pub server: String,
}

impl Default for Settings {
    fn default() -> Self {
        Self { tag: DEFAULT_TAG.into(), server: DEFAULT_SERVER.into() }
    }
}

impl Settings {
    /// The saved settings; a missing, unreadable or invalid value is the default.
    pub fn load(store: &dyn ModelStore) -> Self {
        let stored: Value =
            store.read(SETTINGS_KEY).and_then(|text| serde_json::from_str(&text).ok()).unwrap_or(Value::Null);
        Self::from_json(&stored)
    }

    pub fn from_json(value: &Value) -> Self {
        let mut settings = Self::default();
        if let Some(tag) = value.get("kicadTag").and_then(Value::as_str).filter(|tag| valid_tag(tag)) {
            settings.tag = tag.into();
        }
        if let Some(server) = value.get("kicadServer").and_then(Value::as_str).filter(|s| valid_server(s).is_ok()) {
            settings.server = server.trim_end_matches('/').into();
        }
        settings
    }

    pub fn to_json(&self) -> Value {
        json!({ "kicadTag": self.tag, "kicadServer": self.server })
    }

    pub fn save(&self, store: &dyn ModelStore) -> Result<(), String> {
        store.write(SETTINGS_KEY, &self.to_json().to_string())
    }
}

/// A tag the settings may name: letters, digits, `.`, `-`, `_`.
pub fn valid_tag(tag: &str) -> bool {
    !tag.is_empty()
        && tag.len() <= 64
        && tag.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_'))
}

/// A server the settings may name: an `https://` URL, an `http://` one on this
/// machine only (a test's stub server), or a `file://` folder.
pub fn valid_server(server: &str) -> Result<(), String> {
    let server = server.trim();
    if server.chars().any(char::is_whitespace) || server.is_empty() {
        return Err("the library server is empty or has a space in it".into());
    }
    if server.starts_with("https://") || server.starts_with("file://") {
        return Ok(());
    }
    if let Some(rest) = server.strip_prefix("http://") {
        let host = rest.split(['/', ':']).next().unwrap_or_default();
        if matches!(host, "127.0.0.1" | "localhost" | "[::1]") {
            return Ok(());
        }
        return Err("the library server must be https:// (http:// only on this machine)".into());
    }
    Err("the library server must be an https:// URL".into())
}

// ============================================================================
// URLs
// ============================================================================

/// `text` with everything but RFC 3986's unreserved characters percent-encoded,
/// `/` included: GitLab takes a project id and a file path as one segment each.
pub fn encode(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for byte in text.bytes() {
        if byte.is_ascii_alphanumeric() || matches!(byte, b'-' | b'.' | b'_' | b'~') {
            out.push(byte as char);
        } else {
            out.push_str(&format!("%{byte:02X}"));
        }
    }
    out
}

/// One tag of the three projects on one server.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Remote {
    pub server: String,
    pub tag: String,
}

impl Remote {
    fn project_id(repo: Repo) -> String {
        encode(&format!("{PROJECT_GROUP}/{}", repo.project()))
    }

    /// The raw bytes of `path` in `repo` at the tag.
    pub fn file_url(&self, repo: Repo, path: &str) -> String {
        format!(
            "{}/projects/{}/repository/files/{}/raw?ref={}",
            self.server,
            Self::project_id(repo),
            encode(path),
            encode(&self.tag)
        )
    }

    /// One page of the listing of folder `path` (`""`: the top) in `repo`.
    pub fn tree_url(&self, repo: Repo, path: &str, page: u32) -> String {
        let mut url = format!(
            "{}/projects/{}/repository/tree?ref={}&per_page=100&page={page}",
            self.server,
            Self::project_id(repo),
            encode(&self.tag)
        );
        if !path.is_empty() {
            url.push_str("&path=");
            url.push_str(&encode(path));
        }
        url
    }

    /// Where a human reads the same file: what a part's `Source` names.
    pub fn web_url(&self, repo: Repo, path: &str) -> String {
        let host = self
            .server
            .strip_suffix("/api/v4")
            .unwrap_or(&self.server)
            .to_owned();
        format!("{host}/{PROJECT_GROUP}/{}/-/blob/{}/{path}", repo.project(), self.tag)
    }
}

// ============================================================================
// What a step can be missing
// ============================================================================

/// A file or a folder listing a step read before it was here.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Need {
    File(Repo, String),
    Listing(Repo, String),
}

impl Need {
    pub fn describe(&self) -> String {
        match self {
            Need::File(repo, path) => format!("{}/{path}", repo.project()),
            Need::Listing(repo, path) if path.is_empty() => format!("the list of {}", repo.project()),
            Need::Listing(repo, path) => format!("the list of {}/{path}", repo.project()),
        }
    }
}

/// One entry of a folder listing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Entry {
    pub name: String,
    pub dir: bool,
}

/// GitLab's tree page: `[{ "name", "type": "tree" | "blob", … }]`.
pub fn parse_tree_page(bytes: &[u8]) -> Result<Vec<Entry>, String> {
    let value: Value =
        serde_json::from_slice(bytes).map_err(|e| format!("the library server sent a listing that is not JSON ({e})"))?;
    let rows = value.as_array().ok_or("the library server sent a listing that is not a list")?;
    Ok(rows
        .iter()
        .filter_map(|row| {
            let name = row.get("name")?.as_str()?.to_owned();
            let dir = row.get("type").and_then(Value::as_str) == Some("tree");
            Some(Entry { name, dir })
        })
        .collect())
}

// ============================================================================
// The cache
// ============================================================================

type Key = (Repo, String);

/// What this user fetched: in memory always, and on disk under `dir` when
/// there is one (the desktop).
pub struct Cache {
    dir: Option<PathBuf>,
    files: RefCell<HashMap<Key, Option<Rc<Vec<u8>>>>>,
    listings: RefCell<HashMap<Key, Option<Rc<Vec<Entry>>>>>,
    blobs: RefCell<HashMap<Key, String>>,
}

impl Cache {
    pub fn new(dir: Option<PathBuf>) -> Self {
        Self { dir, files: RefCell::default(), listings: RefCell::default(), blobs: RefCell::default() }
    }

    pub fn dir(&self) -> Option<&std::path::Path> {
        self.dir.as_deref()
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn disk(&self, kind: &str, repo: Repo, path: &str) -> Option<PathBuf> {
        let dir = self.dir.as_ref()?;
        let base = match kind {
            "" => dir.join(repo.folder()),
            kind => dir.join(kind).join(repo.folder()),
        };
        Some(if path.is_empty() { base.join(".root") } else { base.join(path) })
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn write_disk(&self, kind: &str, repo: Repo, path: &str, bytes: &[u8]) {
        let Some(file) = self.disk(kind, repo, path) else { return };
        // A listing of a folder is stored as a FILE named after the folder,
        // under `.listings/`, so it never collides with the folder itself.
        let file = if kind == ".listings" { file.with_extension(listing_extension(&file)) } else { file };
        if let Some(parent) = file.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let partial = file.with_extension(format!("{}.partial", file.extension().and_then(|e| e.to_str()).unwrap_or("")));
        if std::fs::write(&partial, bytes).is_ok() {
            let _ = std::fs::rename(&partial, &file);
        }
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn read_disk(&self, kind: &str, repo: Repo, path: &str) -> Option<Vec<u8>> {
        let file = self.disk(kind, repo, path)?;
        let file = if kind == ".listings" { file.with_extension(listing_extension(&file)) } else { file };
        std::fs::read(file).ok()
    }

    #[cfg(target_arch = "wasm32")]
    fn write_disk(&self, _: &str, _: Repo, _: &str, _: &[u8]) {}

    #[cfg(target_arch = "wasm32")]
    fn read_disk(&self, _: &str, _: Repo, _: &str) -> Option<Vec<u8>> {
        None
    }

    /// `Some(Some(bytes))` cached, `Some(None)` known not to exist, `None`
    /// not known yet.
    pub fn file(&self, repo: Repo, path: &str) -> Option<Option<Rc<Vec<u8>>>> {
        let key = (repo, path.to_owned());
        if let Some(found) = self.files.borrow().get(&key) {
            return Some(found.clone());
        }
        let found = if let Some(bytes) = self.read_disk("", repo, path) {
            Some(Rc::new(bytes))
        } else if self.read_disk(".absent", repo, path).is_some() {
            None
        } else {
            return None;
        };
        self.files.borrow_mut().insert(key, found.clone());
        Some(found)
    }

    pub fn put_file(&self, repo: Repo, path: &str, bytes: Option<Vec<u8>>, blob: Option<String>) {
        match &bytes {
            Some(bytes) => self.write_disk("", repo, path, bytes),
            None => self.write_disk(".absent", repo, path, b""),
        }
        if let Some(blob) = blob {
            self.write_disk(".blobs", repo, path, blob.as_bytes());
            self.blobs.borrow_mut().insert((repo, path.to_owned()), blob);
        }
        self.files.borrow_mut().insert((repo, path.to_owned()), bytes.map(Rc::new));
    }

    /// The git blob id GitLab gave for a fetched file.
    pub fn blob(&self, repo: Repo, path: &str) -> Option<String> {
        let key = (repo, path.to_owned());
        if let Some(blob) = self.blobs.borrow().get(&key) {
            return Some(blob.clone());
        }
        let blob = String::from_utf8(self.read_disk(".blobs", repo, path)?).ok()?;
        self.blobs.borrow_mut().insert(key, blob.clone());
        Some(blob)
    }

    /// Like [`Self::file`], for a folder's listing.
    pub fn listing(&self, repo: Repo, path: &str) -> Option<Option<Rc<Vec<Entry>>>> {
        let key = (repo, path.to_owned());
        if let Some(found) = self.listings.borrow().get(&key) {
            return Some(found.clone());
        }
        let text = String::from_utf8(self.read_disk(".listings", repo, path)?).ok()?;
        let found = if text.starts_with("#absent") {
            None
        } else {
            Some(Rc::new(
                text.lines()
                    .filter(|line| !line.is_empty())
                    .map(|line| match line.strip_suffix('/') {
                        Some(name) => Entry { name: name.into(), dir: true },
                        None => Entry { name: line.into(), dir: false },
                    })
                    .collect(),
            ))
        };
        self.listings.borrow_mut().insert(key, found.clone());
        Some(found)
    }

    pub fn put_listing(&self, repo: Repo, path: &str, entries: Option<Vec<Entry>>) {
        let text = match &entries {
            Some(entries) => entries
                .iter()
                .map(|entry| if entry.dir { format!("{}/\n", entry.name) } else { format!("{}\n", entry.name) })
                .collect::<String>(),
            None => "#absent\n".into(),
        };
        self.write_disk(".listings", repo, path, text.as_bytes());
        self.listings.borrow_mut().insert((repo, path.to_owned()), entries.map(Rc::new));
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn listing_extension(file: &std::path::Path) -> String {
    match file.extension().and_then(|e| e.to_str()) {
        Some(ext) => format!("{ext}.list"),
        None => "list".into(),
    }
}

/// Where the desktop keeps every tag's cache: beside the store's own state
/// (the user's config folder for the app's own store; a test session's store
/// keeps its own, so a test never touches the user's cache).
#[cfg(not(target_arch = "wasm32"))]
pub fn cache_root(store: &dyn ModelStore) -> PathBuf {
    store
        .local_state_dir()
        .unwrap_or_else(crate::plm::config::app_config_dir)
        .join("kicad-library")
        .join("on-demand")
}

/// Where one tag's cache is.
#[cfg(not(target_arch = "wasm32"))]
pub fn cache_dir(store: &dyn ModelStore, tag: &str) -> PathBuf {
    cache_root(store).join(tag)
}

/// Remove every fetched file. Returns what was removed, for the message.
#[cfg(not(target_arch = "wasm32"))]
pub fn clear_cache(store: &dyn ModelStore) -> Result<String, String> {
    let root = cache_root(store);
    if !root.exists() {
        return Ok(format!("the cache at {} is already empty", root.display()));
    }
    std::fs::remove_dir_all(&root).map_err(|e| format!("could not clear {}: {e}", root.display()))?;
    Ok(format!("cleared {}", root.display()))
}

// ============================================================================
// The library a step reads
// ============================================================================

/// Which library a picker reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SourceKind {
    /// KiCad's repositories, fetched on demand.
    Online,
    /// The user's installed KiCad libraries.
    Installed,
}

enum Backend {
    Online { remote: Remote, cache: Cache, misses: RefCell<BTreeSet<Need>>, installed: Option<InstalledFirst> },
    Installed,
}

/// The installed library's three folders, read before a download (desktop
/// only: the web build never sets them).
#[derive(Clone, Debug)]
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
struct InstalledFirst {
    symbols: String,
    footprints: String,
    models: String,
}

impl InstalledFirst {
    fn folder(&self, repo: Repo) -> &str {
        match repo {
            Repo::Symbols => &self.symbols,
            Repo::Footprints => &self.footprints,
            Repo::Models => &self.models,
        }
    }
}

/// A KiCad library laid out like an install: a symbols folder, and the
/// footprint and 3D-model folders the import chain reads.
pub struct Library {
    pub symbols: Folder,
    pub folders: KicadLibrary,
    backend: Backend,
}

fn normalise(path: &str) -> String {
    path.replace('\\', "/").trim_end_matches('/').to_owned()
}

impl Library {
    /// KiCad's repositories at `settings.tag`, cached under `cache` (none: in
    /// memory only).
    pub fn online(settings: &Settings, cache: Option<PathBuf>) -> Self {
        // The root must be an ABSOLUTE path: the chain resolves a relative
        // model path against the footprint's folder, so a relative cache folder
        // (a store rooted at `target/…`) put the folder in the path twice and
        // no model was found. On the desktop it is the cache folder itself, so a
        // fetched file is where the path says.
        #[cfg(not(target_arch = "wasm32"))]
        let cache = cache.map(|dir| std::path::absolute(&dir).unwrap_or(dir));
        let root = match &cache {
            Some(dir) => normalise(&dir.to_string_lossy()),
            None => format!("/kicad-libraries-{}", settings.tag),
        };
        let from = format!("KiCad's libraries at {}, fetched when a part is picked", settings.tag);
        let folder = |repo: Repo| Folder { path: format!("{root}/{}", repo.folder()), from: from.clone() };
        Self {
            symbols: folder(Repo::Symbols),
            folders: KicadLibrary { footprints: folder(Repo::Footprints), models: folder(Repo::Models) },
            backend: Backend::Online {
                remote: Remote { server: settings.server.clone(), tag: settings.tag.clone() },
                cache: Cache::new(cache),
                misses: RefCell::default(),
                installed: None,
            },
        }
    }

    /// This online library, reading first from the user's installed KiCad
    /// libraries (`symbols` and `folders`, as [`Library::installed`] finds
    /// them): a file the install holds at the same place is never downloaded.
    /// A folder that is not there changes nothing. Desktop only.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn installed_first(mut self, symbols: &Folder, folders: &KicadLibrary) -> Self {
        if let Backend::Online { installed, .. } = &mut self.backend {
            *installed = Some(InstalledFirst {
                symbols: normalise(&symbols.path),
                footprints: normalise(&folders.footprints.path),
                models: normalise(&folders.models.path),
            });
        }
        self
    }

    /// Whether this online library reads an installed library first.
    pub fn reads_installed_first(&self) -> bool {
        let Backend::Online { installed: Some(installed), .. } = &self.backend else { return false };
        [&installed.symbols, &installed.footprints, &installed.models].iter().any(|dir| std::path::Path::new(dir.as_str()).is_dir())
    }

    /// The installed copy of `path` (a file of this online library), when the
    /// install holds it: its path on the disk.
    pub fn installed_file(&self, path: &str) -> Option<String> {
        let (repo, inner) = self.locate(path)?;
        self.installed_path(repo, &inner, false)
    }

    /// `inner` of `repo` in the installed library, when it is there as a file
    /// (or, with `dir`, a footprint or model folder).
    fn installed_path(&self, repo: Repo, inner: &str, dir: bool) -> Option<String> {
        let Backend::Online { installed: Some(installed), .. } = &self.backend else { return None };
        if inner.is_empty() || (dir && repo == Repo::Symbols) {
            return None;
        }
        let path = format!("{}/{inner}", installed.folder(repo));
        let on_disk = std::path::Path::new(&path);
        let found = if dir { on_disk.is_dir() } else { on_disk.is_file() };
        found.then_some(path)
    }

    /// The installed KiCad libraries: the folders the KiCad import uses, and
    /// the symbols folder beside them.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn installed(store: &dyn ModelStore) -> Self {
        let env = |name: &str| std::env::var(name).ok();
        let folders = KicadLibrary::load(store, &env, &kicad_import::DiskFiles);
        let symbols = Folder {
            path: crate::panels::kicad_library::symbols_folder(&env, &folders.footprints.path, &kicad_import::DiskFiles),
            from: "KiCad's symbol folder variable, else beside the footprints folder".into(),
        };
        Self::installed_at(symbols, folders)
    }

    /// The installed source over given folders (the tests' and a call's).
    pub fn installed_at(symbols: Folder, folders: KicadLibrary) -> Self {
        Self { symbols, folders, backend: Backend::Installed }
    }

    pub fn kind(&self) -> SourceKind {
        match self.backend {
            Backend::Online { .. } => SourceKind::Online,
            Backend::Installed => SourceKind::Installed,
        }
    }

    pub fn remote(&self) -> Option<&Remote> {
        match &self.backend {
            Backend::Online { remote, .. } => Some(remote),
            Backend::Installed => None,
        }
    }

    pub fn cache(&self) -> Option<&Cache> {
        match &self.backend {
            Backend::Online { cache, .. } => Some(cache),
            Backend::Installed => None,
        }
    }

    fn root(&self) -> String {
        let symbols = normalise(&self.symbols.path);
        symbols.strip_suffix("/symbols").unwrap_or(&symbols).to_owned()
    }

    /// `path` as `(repo, path in the repo)`, when it is inside this library.
    fn locate(&self, path: &str) -> Option<(Repo, String)> {
        let path = normalise(path);
        let rest = path.strip_prefix(&self.root())?.strip_prefix('/')?;
        let (folder, inner) = rest.split_once('/').unwrap_or((rest, ""));
        let repo = Repo::of_folder(folder)?;
        // A path that climbs out is not one of the library's files.
        if inner.split('/').any(|part| part == ".." || part == ".") {
            return None;
        }
        Some((repo, inner.to_owned()))
    }

    fn miss(&self, need: Need) {
        if let Backend::Online { misses, .. } = &self.backend {
            misses.borrow_mut().insert(need);
        }
    }

    /// What the last step read before it was here, cleared.
    pub fn take_misses(&self) -> Vec<Need> {
        match &self.backend {
            Backend::Online { misses, .. } => std::mem::take(&mut *misses.borrow_mut()).into_iter().collect(),
            Backend::Installed => vec![],
        }
    }

    /// A folder's entries when they are known, WITHOUT asking for them: the
    /// search reads only what the user has already listed.
    pub fn known_list(&self, dir: &str) -> Option<Vec<Entry>> {
        match &self.backend {
            Backend::Online { cache, .. } => {
                let (repo, path) = self.locate(dir)?;
                if let Some(local) = self.installed_path(repo, &path, true) {
                    return Some(installed_entries(&local));
                }
                cache.listing(repo, &path).map(|found| found.map(|rc| (*rc).clone()).unwrap_or_default())
            }
            Backend::Installed => Some(self.entries(dir)),
        }
    }

    /// A folder's entries, each marked folder or file.
    pub fn entries(&self, dir: &str) -> Vec<Entry> {
        match &self.backend {
            Backend::Online { cache, .. } => {
                let Some((repo, path)) = self.locate(dir) else { return vec![] };
                if let Some(local) = self.installed_path(repo, &path, true) {
                    return installed_entries(&local);
                }
                match cache.listing(repo, &path) {
                    Some(found) => found.map(|rc| (*rc).clone()).unwrap_or_default(),
                    None => {
                        self.miss(Need::Listing(repo, path));
                        vec![]
                    }
                }
            }
            Backend::Installed => installed_entries(dir),
        }
    }

    /// The repository, path and blob of a file this library read: what a
    /// part's `Source` names.
    pub fn origin(&self, path: &str) -> Option<(Repo, String, Option<String>)> {
        let (repo, inner) = self.locate(path)?;
        let blob = self.cache().and_then(|cache| cache.blob(repo, &inner));
        Some((repo, inner, blob))
    }
}

#[cfg(not(target_arch = "wasm32"))]
fn installed_entries(dir: &str) -> Vec<Entry> {
    let mut entries: Vec<Entry> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .map(|entry| Entry {
            name: entry.file_name().to_string_lossy().into_owned(),
            dir: entry.file_type().map(|t| t.is_dir()).unwrap_or(false),
        })
        .collect();
    entries.sort_by(|a, b| a.name.cmp(&b.name));
    entries
}

#[cfg(target_arch = "wasm32")]
fn installed_entries(_: &str) -> Vec<Entry> {
    vec![]
}

impl KicadFiles for Library {
    fn available(&self) -> bool {
        match self.backend {
            Backend::Online { .. } => true,
            Backend::Installed => kicad_import::DiskFiles.available(),
        }
    }

    fn read(&self, path: &str) -> Option<Vec<u8>> {
        match &self.backend {
            Backend::Online { cache, .. } => {
                let (repo, inner) = self.locate(path)?;
                if inner.is_empty() {
                    return None;
                }
                if let Some(bytes) = self.installed_path(repo, &inner, false).and_then(|local| kicad_import::DiskFiles.read(&local)) {
                    return Some(bytes);
                }
                match cache.file(repo, &inner) {
                    Some(found) => found.map(|rc| (*rc).clone()),
                    None => {
                        self.miss(Need::File(repo, inner));
                        None
                    }
                }
            }
            Backend::Installed => kicad_import::DiskFiles.read(path),
        }
    }

    fn is_file(&self, path: &str) -> bool {
        match &self.backend {
            Backend::Online { cache, .. } => {
                let Some((repo, inner)) = self.locate(path) else { return false };
                if self.installed_path(repo, &inner, false).is_some() {
                    return true;
                }
                if let Some(found) = cache.file(repo, &inner) {
                    return found.is_some();
                }
                // Known from the parent's listing when it was listed; never
                // fetched for: `is_file` only words a message.
                let (parent, name) = inner.rsplit_once('/').unwrap_or(("", &inner));
                cache
                    .listing(repo, parent)
                    .flatten()
                    .is_some_and(|entries| entries.iter().any(|e| !e.dir && e.name == name))
            }
            Backend::Installed => kicad_import::DiskFiles.is_file(path),
        }
    }

    fn is_dir(&self, path: &str) -> bool {
        match &self.backend {
            Backend::Online { cache, .. } => {
                let Some((repo, inner)) = self.locate(path) else { return false };
                if inner.is_empty() || self.installed_path(repo, &inner, true).is_some() {
                    return true;
                }
                let (parent, name) = inner.rsplit_once('/').unwrap_or(("", &inner));
                cache
                    .listing(repo, parent)
                    .flatten()
                    .is_some_and(|entries| entries.iter().any(|e| e.dir && e.name == name))
            }
            Backend::Installed => kicad_import::DiskFiles.is_dir(path),
        }
    }

    fn list(&self, dir: &str) -> Vec<String> {
        self.entries(dir).into_iter().map(|entry| entry.name).collect()
    }
}

// ============================================================================
// Running a step until nothing is missing
// ============================================================================

/// A reply that has not been taken yet.
type Slot = Arc<Mutex<Option<net::Result<net::Response>>>>;

struct InFlight {
    need: Need,
    page: u32,
    slot: Slot,
}

/// Where a [`Job`] is.
pub enum Poll<T> {
    /// Still fetching: how many requests are done, how many are queued, and
    /// what is being fetched now.
    Pending { fetched: usize, queued: usize, current: Option<String> },
    Done(Result<T, String>),
}

/// A step of the chain, run until it misses nothing: each round fetches what
/// the last run of the step missed, one request at a time and at most four a
/// second ([`REQUEST_GAP_SECONDS`]), then runs the step again.
pub struct Job<T> {
    step: Box<dyn FnMut(&Library) -> T>,
    /// What to fetch, with the listing page each starts at.
    queue: VecDeque<(Need, u32)>,
    in_flight: Option<InFlight>,
    /// A listing's pages so far, while its next page is fetched.
    pages: Vec<Entry>,
    last_start: Option<f64>,
    fetched: usize,
    rounds: usize,
}

impl<T> Job<T> {
    pub fn new(step: impl FnMut(&Library) -> T + 'static) -> Self {
        Self {
            step: Box::new(step),
            queue: VecDeque::new(),
            in_flight: None,
            pages: vec![],
            last_start: None,
            fetched: 0,
            rounds: 0,
        }
    }

    /// Advance: take a reply that arrived, start the next request when the gap
    /// allows, or run the step. `now` is seconds on any steady clock (the
    /// frame's time). A `Pending` asks the caller to poll again soon.
    pub fn poll(&mut self, library: &Library, now: f64) -> Poll<T> {
        loop {
            if self.in_flight.is_some() {
                let reply = self.in_flight.as_ref().and_then(|flight| flight.slot.lock().ok()?.take());
                let Some(reply) = reply else { return self.pending() };
                let flight = self.in_flight.take().expect("a request in flight");
                if let Err(error) = self.take_reply(library, flight.need, flight.page, reply) {
                    return Poll::Done(Err(error));
                }
                continue;
            }
            if let Some((need, page)) = self.queue.front().cloned() {
                let Some(remote) = library.remote().cloned() else {
                    return Poll::Done(Err("an installed library has nothing to fetch".into()));
                };
                if let Some(folder) = remote.server.strip_prefix("file://") {
                    // Recorded fixtures: answered here and now, no network.
                    self.queue.pop_front();
                    let reply = folder_reply(folder, &remote, &need);
                    if let Err(error) = self.take_reply(library, need, page, Ok(reply)) {
                        return Poll::Done(Err(error));
                    }
                    continue;
                }
                if self.last_start.is_some_and(|last| now - last < REQUEST_GAP_SECONDS) {
                    return self.pending();
                }
                self.queue.pop_front();
                let url = match &need {
                    Need::File(repo, path) => remote.file_url(*repo, path),
                    Need::Listing(repo, path) => remote.tree_url(*repo, path, page),
                };
                let slot: Slot = Arc::default();
                let into = slot.clone();
                net::fetch(request(&url), move |reply| {
                    if let Ok(mut slot) = into.lock() {
                        *slot = Some(reply);
                    }
                });
                self.last_start = Some(now);
                self.in_flight = Some(InFlight { need, page, slot });
                return self.pending();
            }
            library.take_misses();
            let out = (self.step)(library);
            let misses = library.take_misses();
            if misses.is_empty() {
                return Poll::Done(Ok(out));
            }
            self.rounds += 1;
            if self.rounds > MAX_ROUNDS {
                return Poll::Done(Err(format!(
                    "stopped after {MAX_ROUNDS} rounds of fetching; still missing {}",
                    misses[0].describe()
                )));
            }
            self.queue.extend(misses.into_iter().map(|need| (need, 1)));
        }
    }

    /// The step's result, fetching on THIS thread until it is done: the
    /// desktop's automation and the tests. Never on the UI thread of the web
    /// build, which cannot wait.
    #[cfg(not(target_arch = "wasm32"))]
    pub fn run_blocking(mut self, library: &Library) -> Result<T, String> {
        let start = std::time::Instant::now();
        loop {
            match self.poll(library, start.elapsed().as_secs_f64()) {
                Poll::Done(result) => return result,
                Poll::Pending { .. } => std::thread::sleep(std::time::Duration::from_millis(10)),
            }
        }
    }

    fn pending(&self) -> Poll<T> {
        Poll::Pending {
            fetched: self.fetched,
            queued: self.queue.len() + usize::from(self.in_flight.is_some()),
            current: self.in_flight.as_ref().map(|flight| flight.need.describe()),
        }
    }

    fn take_reply(
        &mut self,
        library: &Library,
        need: Need,
        page: u32,
        reply: net::Result<net::Response>,
    ) -> Result<(), String> {
        self.fetched += 1;
        let cache = library.cache().ok_or("an installed library has no cache")?;
        let reply = reply.map_err(|error| {
            format!(
                "could not reach the KiCad library server for {} ({error}); check the connection, or use the \
                 installed KiCad libraries",
                need.describe()
            )
        })?;
        let absent = reply.status == 404;
        if !reply.ok && !absent {
            self.pages.clear();
            return Err(refusal(&need, &reply));
        }
        match need {
            Need::File(repo, path) => {
                let blob = reply.headers.get("x-gitlab-blob-id").map(str::to_owned);
                cache.put_file(repo, &path, (!absent).then_some(reply.bytes), blob);
            }
            Need::Listing(repo, path) => {
                if absent {
                    self.pages.clear();
                    cache.put_listing(repo, &path, None);
                    return Ok(());
                }
                self.pages.extend(parse_tree_page(&reply.bytes)?);
                let next = reply
                    .headers
                    .get("x-next-page")
                    .and_then(|next| next.trim().parse::<u32>().ok())
                    .filter(|next| *next > page);
                match next {
                    // The next page goes first, before anything queued.
                    Some(next) => self.queue.push_front((Need::Listing(repo, path), next)),
                    None => cache.put_listing(repo, &path, Some(std::mem::take(&mut self.pages))),
                }
            }
        }
        Ok(())
    }
}

/// The request for one URL: a plain client name and nothing that names the
/// user; in the browser no cookies and no Referer.
fn request(url: &str) -> net::Request {
    let mut request = net::Request::get(url);
    request.anonymous = true;
    #[cfg(not(target_arch = "wasm32"))]
    request.headers.insert("User-Agent", USER_AGENT);
    request
}

/// A reply that is neither the file nor "no such file", said plainly.
fn refusal(need: &Need, reply: &net::Response) -> String {
    match reply.status {
        429 => format!(
            "the KiCad library server is limiting requests (HTTP 429) while fetching {}; wait a minute and try again",
            need.describe()
        ),
        status => format!(
            "the KiCad library server answered HTTP {status} {} for {}",
            reply.status_text,
            need.describe()
        ),
    }
}

/// A `file://` server's answer: `<folder>/<project>/<path>` read off the disk,
/// shaped like GitLab's (a 404 for a missing file, a tree page for a folder).
fn folder_reply(folder: &str, _remote: &Remote, need: &Need) -> net::Response {
    let reply = |status: u16, bytes: Vec<u8>| net::Response {
        url: String::new(),
        ok: status == 200,
        status,
        status_text: if status == 200 { "OK".into() } else { "Not Found".into() },
        headers: net::Headers::default(),
        bytes,
    };
    #[cfg(not(target_arch = "wasm32"))]
    {
        let base = std::path::Path::new(folder);
        match need {
            Need::File(repo, path) => match std::fs::read(base.join(repo.project()).join(path)) {
                Ok(bytes) => reply(200, bytes),
                Err(_) => reply(404, vec![]),
            },
            Need::Listing(repo, path) => {
                let dir = base.join(repo.project()).join(path);
                if !dir.is_dir() {
                    return reply(404, vec![]);
                }
                let rows: Vec<Value> = installed_entries(&dir.to_string_lossy())
                    .into_iter()
                    .filter(|entry| !entry.name.starts_with('.'))
                    .map(|entry| json!({ "name": entry.name, "type": if entry.dir { "tree" } else { "blob" } }))
                    .collect();
                reply(200, Value::Array(rows).to_string().into_bytes())
            }
        }
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (folder, need);
        reply(404, vec![])
    }
}

// ============================================================================
// Symbols: KiCad 10's folder per library, and 9.x's file per library
// ============================================================================

/// How a symbol library is stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum LibraryKind {
    /// KiCad 10: `<name>.kicad_symdir/`, one `.kicad_sym` per symbol.
    Folder,
    /// KiCad 9 and before: one `<name>.kicad_sym` holding every symbol.
    File,
}

/// One symbol library.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SymbolLibrary {
    pub name: String,
    pub kind: LibraryKind,
}

/// The symbol libraries in the symbols folder, sorted by name. A name stored
/// both ways is listed once, as the folder.
pub fn symbol_libraries(library: &Library) -> Vec<SymbolLibrary> {
    libraries_in(&library.entries(&library.symbols.path))
}

fn libraries_in(entries: &[Entry]) -> Vec<SymbolLibrary> {
    let mut found: Vec<SymbolLibrary> = entries
        .iter()
        .filter_map(|entry| {
            if let Some(name) = entry.name.strip_suffix(".kicad_symdir") {
                Some(SymbolLibrary { name: name.into(), kind: LibraryKind::Folder })
            } else {
                entry
                    .name
                    .strip_suffix(".kicad_sym")
                    .filter(|_| !entry.dir)
                    .map(|name| SymbolLibrary { name: name.into(), kind: LibraryKind::File })
            }
        })
        .collect();
    found.sort();
    found.dedup_by(|later, earlier| later.name == earlier.name);
    found
}

fn library_path(library: &Library, lib: &SymbolLibrary) -> String {
    match lib.kind {
        LibraryKind::Folder => format!("{}/{}.kicad_symdir", normalise(&library.symbols.path), lib.name),
        LibraryKind::File => format!("{}/{}.kicad_sym", normalise(&library.symbols.path), lib.name),
    }
}

/// The names of the symbols in one library, sorted.
pub fn library_symbols(library: &Library, lib: &SymbolLibrary) -> Result<Vec<String>, String> {
    let path = library_path(library, lib);
    let mut names = match lib.kind {
        LibraryKind::Folder => library
            .list(&path)
            .into_iter()
            .filter_map(|name| name.strip_suffix(".kicad_sym").map(str::to_owned))
            .collect(),
        LibraryKind::File => {
            let bytes = library.read(&path).ok_or_else(|| format!("symbol library {} not found: looked for {path}", lib.name))?;
            symbol_names(&String::from_utf8_lossy(&bytes))
        }
    };
    names.sort();
    Ok(names)
}

/// The names of a `.kicad_sym` library's symbols, read off the text without
/// parsing it: each `(symbol "…"` one level inside `(kicad_symbol_lib`. A
/// unit's own `(symbol "R_0_1"` sits a level deeper and is not listed.
pub fn symbol_names(text: &str) -> Vec<String> {
    top_level_symbols(text).into_iter().map(|(name, _)| name).collect()
}

/// Each top-level `(symbol "name" …)` of a library text: its name and its
/// whole text.
fn top_level_symbols(text: &str) -> Vec<(String, &str)> {
    let bytes = text.as_bytes();
    let mut found = Vec::new();
    let mut depth = 0usize;
    let mut index = 0usize;
    let mut open: Option<(usize, String)> = None;
    while index < bytes.len() {
        match bytes[index] {
            b'"' => {
                index += 1;
                while index < bytes.len() && bytes[index] != b'"' {
                    index += if bytes[index] == b'\\' { 2 } else { 1 };
                }
            }
            b'(' => {
                if depth == 1 && text[index + 1..].starts_with("symbol") {
                    let after = &text[index + 7..];
                    if after.starts_with(char::is_whitespace) {
                        if let Some(rest) = after.trim_start().strip_prefix('"') {
                            open = Some((index, quoted(rest)));
                        }
                    }
                }
                depth += 1;
            }
            b')' => {
                depth = depth.saturating_sub(1);
                if depth == 1 {
                    if let Some((start, name)) = open.take() {
                        found.push((name, &text[start..=index]));
                    }
                }
            }
            _ => {}
        }
        index += 1;
    }
    found
}

/// The text of a quoted string whose opening quote is already consumed, up
/// to its closing quote, with `\"` and `\\` unescaped.
fn quoted(rest: &str) -> String {
    let mut out = String::new();
    let mut chars = rest.chars();
    while let Some(c) = chars.next() {
        match c {
            '"' => break,
            '\\' => out.extend(chars.next()),
            c => out.push(c),
        }
    }
    out
}

/// The symbol a one-symbol file's symbol `extends`, if any.
fn extends_of(symbol_text: &str) -> Option<String> {
    let at = symbol_text.find("(extends")?;
    let rest = symbol_text[at + "(extends".len()..].trim_start().strip_prefix('"')?;
    Some(quoted(rest))
}

/// One symbol, `library:name`, read with every symbol it derives from, and the
/// importer's warnings. A KiCad 10 symbol file holds one symbol, and a derived
/// symbol's parent is a file of its own; they are read together as one
/// library text, so the importer resolves `extends` as it does in a 9.x file.
pub fn read_symbol(library: &Library, lib: &SymbolLibrary, name: &str) -> Result<(Symbol, Vec<String>), String> {
    let id = format!("{}:{name}", lib.name);
    let text = match lib.kind {
        LibraryKind::File => {
            let path = library_path(library, lib);
            let bytes = library.read(&path).ok_or_else(|| format!("symbol library {} not found: looked for {path}", lib.name))?;
            String::from_utf8(bytes).map_err(|_| format!("{path} is not UTF-8 text"))?
        }
        LibraryKind::Folder => {
            let dir = library_path(library, lib);
            let mut wanted = name.to_owned();
            let mut seen = BTreeSet::new();
            let mut bodies: Vec<String> = Vec::new();
            let mut version = None;
            // Each missing file is one more round of the job; reading the whole
            // chain before returning would cost one round per ancestor anyway.
            while seen.insert(wanted.clone()) && seen.len() <= 32 {
                let path = format!("{dir}/{wanted}.kicad_sym");
                let bytes = library.read(&path).ok_or_else(|| format!("symbol {}:{wanted} not found: looked for {path}", lib.name))?;
                let text = String::from_utf8(bytes).map_err(|_| format!("{path} is not UTF-8 text"))?;
                version = version.or_else(|| file_version(&text));
                let symbols = top_level_symbols(&text);
                let Some((_, body)) = symbols.iter().find(|(found, _)| *found == wanted).or(symbols.first()) else {
                    return Err(format!("{path} holds no symbol"));
                };
                let parent = extends_of(body);
                bodies.push((*body).to_owned());
                match parent {
                    Some(parent) => wanted = parent,
                    None => break,
                }
            }
            format!(
                "(kicad_symbol_lib\n\t(version {})\n\t(generator \"brep_part_library\")\n{}\n)",
                version.unwrap_or_else(|| "20251024".into()),
                bodies.join("\n")
            )
        }
    };
    let report = kicad::import_library(&text, &lib.name).map_err(|error| format!("{id}: {error}"))?;
    let symbol = report
        .symbols
        .into_iter()
        .find(|symbol| symbol.library_id == id)
        .ok_or_else(|| format!("no symbol {id} this importer reads"))?;
    Ok((symbol, report.warnings))
}

fn file_version(text: &str) -> Option<String> {
    let at = text.find("(version")?;
    let rest = text[at + "(version".len()..].trim_start();
    let end = rest.find(|c: char| !c.is_ascii_digit())?;
    (end > 0).then(|| rest[..end].to_owned())
}

/// A symbol's footprint link, for the picker: the one it names, or the
/// filters a generic symbol offers.
pub fn footprint_link(symbol: &Symbol) -> FootprintLink {
    kicad::footprint_link(symbol)
}

/// The footprints a generic symbol's filters offer, `(library, name)`. Online
/// this lists every footprint library once (cached per tag after that).
pub fn footprint_choices(library: &Library, filters: &[String]) -> Vec<(String, String)> {
    kicad_import::footprint_candidates(filters, &library.folders, library)
}

/// One symbol through the whole chain: symbol, footprint as `choice` says,
/// and the footprint's model, read but not parsed (`KicadPart::parsed`).
pub fn resolve_part(
    library: &Library,
    lib: &SymbolLibrary,
    name: &str,
    choice: &FootprintChoice,
) -> Result<KicadPart, String> {
    let (symbol, warnings) = read_symbol(library, lib, name)?;
    let mut part = kicad_import::part_from_symbol(symbol, choice, &library.folders, library);
    part.notes.splice(0..0, warnings);
    Ok(part)
}

// ============================================================================
// Search
// ============================================================================

/// Symbols whose `library:name` holds every word of `query`
/// (case-insensitive), over the libraries whose listing is already known: the
/// exact name first, then names the first word starts, then the rest; each
/// group by id. Returns the matches, at most `limit`, and how many there were.
pub fn search(library: &Library, libraries: &[SymbolLibrary], query: &str, limit: usize) -> (Vec<(String, String)>, usize) {
    let words: Vec<String> = query.split_whitespace().map(str::to_lowercase).collect();
    let mut hits: Vec<(u8, String, String)> = Vec::new();
    for lib in libraries.iter().filter(|lib| lib.kind == LibraryKind::Folder) {
        let Some(entries) = library.known_list(&library_path(library, lib)) else { continue };
        for entry in entries {
            let Some(name) = entry.name.strip_suffix(".kicad_sym") else { continue };
            let id = format!("{}:{name}", lib.name).to_lowercase();
            if !words.iter().all(|word| id.contains(word.as_str())) {
                continue;
            }
            let lower = name.to_lowercase();
            let rank = match words.first() {
                Some(first) if words.len() == 1 && lower == *first => 0,
                Some(first) if lower.starts_with(first.as_str()) => 1,
                _ => 2,
            };
            hits.push((rank, lib.name.clone(), name.to_owned()));
        }
    }
    hits.sort();
    let total = hits.len();
    hits.truncate(limit);
    (hits.into_iter().map(|(_, lib, name)| (lib, name)).collect(), total)
}

/// How many of `libraries`' listings are known, of how many: "search all"
/// lists the rest.
pub fn listed_count(library: &Library, libraries: &[SymbolLibrary]) -> (usize, usize) {
    let folders: Vec<&SymbolLibrary> = libraries.iter().filter(|lib| lib.kind == LibraryKind::Folder).collect();
    let known = folders.iter().filter(|lib| library.known_list(&library_path(library, lib)).is_some()).count();
    (known, folders.len())
}

/// List every folder library, so [`search`] covers them all.
pub fn list_all(library: &Library, libraries: &[SymbolLibrary]) {
    for lib in libraries.iter().filter(|lib| lib.kind == LibraryKind::Folder) {
        library.list(&library_path(library, lib));
    }
}

// ============================================================================
// The part document
// ============================================================================

/// What a part made from the library says about where it came from: the
/// source, tag, ids and files (with their git blob ids when fetched).
pub fn source_note(library: &Library, part: &KicadPart) -> String {
    let what = match library.remote() {
        Some(remote) => format!("KiCad libraries {} ({PROJECT_GROUP} on {})", remote.tag, host_of(&remote.server)),
        None => "installed KiCad libraries".to_owned(),
    };
    let mut items: Vec<String> = Vec::new();
    if let Some(symbol) = &part.symbol {
        items.push(format!("symbol {}", symbol.library_id));
    }
    let mut file = |label: &str, path: &str| {
        if let Some(local) = library.installed_file(path) {
            items.push(format!("{label} {local} (installed KiCad library)"));
        } else if let Some((repo, inner, blob)) = library.origin(path) {
            let blob = blob.map(|b| format!(" blob {}", &b[..b.len().min(12)])).unwrap_or_default();
            items.push(format!("{label} {}/{inner}{blob}", repo.project()));
        } else {
            items.push(format!("{label} {path}"));
        }
    };
    if let Some(footprint) = &part.footprint_file {
        file("footprint", footprint);
    }
    if let Some(step) = part.model.as_ref().map(|m| m.step_file.clone()).or(part.step.as_ref().map(|s| s.step_file.clone())) {
        file("model", &step);
    }
    format!("{what}: {}", items.join("; "))
}

fn host_of(server: &str) -> String {
    server.split("://").nth(1).unwrap_or(server).split('/').next().unwrap_or(server).to_owned()
}

/// Where each piece of `part` came from when `library` reads the installed
/// library first: `(piece, from the install)` for the symbol, footprint and 3D
/// model the part has. Empty for a library that does not (installed only, the
/// web build, or no install found), where nothing needs saying.
pub fn piece_origins(library: &Library, lib: &SymbolLibrary, name: &str, part: &KicadPart) -> Vec<(&'static str, bool)> {
    if !library.reads_installed_first() {
        return vec![];
    }
    let mut out = vec![];
    if part.symbol.is_some() {
        let file = match lib.kind {
            LibraryKind::Folder => format!("{}/{name}.kicad_sym", library_path(library, lib)),
            LibraryKind::File => library_path(library, lib),
        };
        out.push(("symbol", library.installed_file(&file).is_some()));
    }
    if let Some(file) = &part.footprint_file {
        out.push(("footprint", library.installed_file(file).is_some()));
    }
    if let Some(step) = part.model.as_ref().map(|m| m.step_file.clone()).or(part.step.as_ref().map(|s| s.step_file.clone())) {
        out.push(("3D model", library.installed_file(&step).is_some()));
    }
    out
}

/// The review's line for [`piece_origins`]: "From your installed KiCad
/// library: footprint, 3D model. Downloaded: symbol." Empty when it is empty.
pub fn piece_origins_line(origins: &[(&str, bool)]) -> String {
    let list = |installed: bool| origins.iter().filter(|(_, i)| *i == installed).map(|(p, _)| *p).collect::<Vec<_>>().join(", ");
    let (local, fetched) = (list(true), list(false));
    let mut line = vec![];
    if !local.is_empty() {
        line.push(format!("From your installed KiCad library: {local}."));
    }
    if !fetched.is_empty() {
        line.push(format!("Downloaded from KiCad's server: {fetched}."));
    }
    line.join(" ")
}

/// The license note a part carries.
pub fn license_note() -> String {
    format!("{LICENSE_LINE}: {LICENSE_URL}")
}

/// The part, made into a fresh part document carrying its source and license
/// in its part attributes: `(document JSON, what the import did)`.
///
/// The kernel's parts library is one store per thread holding the OPEN
/// document's parts, and the scratch state built here would install its own
/// (empty) library into it: the open document would lose the parts it already
/// placed (the second library insert dropped the first). The store is put back
/// as it was, whatever the outcome.
pub fn part_document(library: &Library, part: &KicadPart) -> Result<(String, kicad_import::Imported), String> {
    let open = brep_render::brep_kernel::parts_library_map();
    let made = scratch_part_document(library, part);
    brep_render::brep_kernel::install_parts_library(&open);
    made
}

fn scratch_part_document(library: &Library, part: &KicadPart) -> Result<(String, kicad_import::Imported), String> {
    let mut state = brep_render::engine_state::EngineState::new();
    let parsed = part.clone().parsed();
    let imported = kicad_import::import_part(&mut state, &parsed)?;
    state.set_document_part_attribute("Source", json!(source_note(library, &parsed)))?;
    state.set_document_part_attribute("License", json!(license_note()))?;
    if let Some(description) = parsed.symbol.as_ref().map(|s| s.description.trim()).filter(|d| !d.is_empty()) {
        state.set_document_part_attribute("Description", json!(description))?;
    }
    // Where the part came from and its license stay on it: locked against every
    // in-app edit (brep_render::attribute_locks, owner 2026-12-07).
    state.lock_document_part_attributes(&["License", "Source"]);
    Ok((state.history_request_json(), imported))
}

/// The key an inserted part's component names as its source: the library,
/// tag and id, never a file in the user's store.
pub fn source_key(library: &Library, id: &str) -> String {
    match library.remote() {
        Some(remote) => format!("kicad-libraries@{}:{id}", remote.tag),
        None => format!("kicad-installed:{id}"),
    }
}

