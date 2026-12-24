//! The persistent-storage / filesystem seam — the ONE platform exception in
//! the engine-native UI. Settings, dock layout, and model documents all use the
//! same [`ModelStore::read`] / [`ModelStore::write`] API. Only its backend differs:
//! desktop writes files; the browser mirrors an ASYNC, swappable
//! `mirror_store::StoreBackend` — IndexedDB today, a remote server next — into
//! memory and writes behind it, which is what keeps this whole API synchronous.
//!
//! Desktop reads the real filesystem on every call. The browser CANNOT: IndexedDB
//! has no synchronous read on the main thread, so "go to the live filesystem every
//! time" is not implementable there — the mirror is not a convenience, it is the
//! only way this API can be synchronous at all. What the mirror owes in exchange
//! is that it never falls behind the storage it stands for, and the key space has
//! MORE than one writer: every other tab of the same origin. So each tab announces
//! the key it committed and re-reads the keys it is told about
//! (`mirror_store::MirrorStore::refresh_key`, over the `brep-app:store` broadcast
//! in `web_model`). Save a part in one tab and the tab holding the assembly can
//! insert it — no reload.

/// Reserved persistent-object names used internally for application state.
pub const SETTINGS_KEY: &str = "@settings";
pub const FEATURE_PALETTE_DISPLAY_KEY: &str = "@feature_palette_display";
pub const DOCK_LAYOUT_KEY: &str = "@dock_layout";
/// Pinned explorer locations (a JSON array of navigable location strings),
/// persisted through the ordinary `read`/`write` CRUD like the other reserved
/// keys so the sidebar needs no dedicated trait surface.
pub const PINNED_KEY: &str = "@pinned";
/// The AUTOSAVE blob: every open document that had unsaved changes the last
/// time the shell's autosave fired (see `crate::recovery`), so a crash, a
/// closed tab or a reload can offer that work back. Written debounced, removed
/// the moment nothing is dirty; never listed as a document.
pub const RECOVERY_KEY: &str = "@recovery";
/// The KiCad library folders the KiCad import last used (`panels::kicad_import`).
/// Desktop only: the web build cannot read a KiCad library, so it never writes it.
pub const KICAD_LIBRARY_KEY: &str = "@kicad_library";
/// The part library sources' settings (`part_library::kicad_online::Settings`):
/// the KiCad libraries release tag and server Insert component's online source
/// reads. Kept on this machine (a LOCAL key), beside the cache it names; a
/// PLM server keeps no copy.
pub const PART_LIBRARY_KEY: &str = "@part_library";
/// The adoption importer's ledgers (`plm::adoption::ImportLedgers`), per PLM
/// server and per imported folder: what a stopped import resumes from. It
/// never leaves the machine — it records THIS machine's runs against a
/// server, and the source tree it describes is on this machine.
pub const PLM_IMPORT_KEY: &str = "@plm_import";
/// Explicitly installed executable packages stay on this machine, including in PLM mode.
pub const PLUGINS_KEY: &str = "@plugins";
/// Explicitly saved JavaScript editor source, local even in PLM mode.
pub const JAVASCRIPT_DRAFT_KEY: &str = "@javascript_draft";
/// Recent document identities, shared through the user preference store.
pub const RECENT_DOCUMENTS_KEY: &str = "@recent_documents";
/// The File menu's recent-document thumbnails (`plm::thumbnail::recent`): ONE
/// JSON map, store name → base64 PNG, pruned to [`RECENT_DOCUMENTS_KEY`]'s
/// names, so it is bounded by the recent list. Local, not a preference: a
/// picture cache of this machine's saves, never sent to a PLM server (which
/// keeps its own thumbnail per revision). One reserved name rather than a key
/// derived per document, because a derived name would fall through
/// [`KeySpace::of`] to `Documents` — listed by Open, written as a model file,
/// routed to the PLM server.
pub const RECENT_THUMBNAILS_KEY: &str = "@recent_thumbnails";
/// The File menu's last known name of each recent PLM document
/// (`panels::file::refresh_recent_labels`): ONE JSON map, identity → {number,
/// revision, name}, pruned to [`RECENT_DOCUMENTS_KEY`]'s names. Local, like
/// the thumbnails: what this machine last read from the PLM's index, so the
/// list still names its entries while the server is out of reach.
pub const RECENT_LABELS_KEY: &str = "@recent_labels";

/// The reserved names that are a user's PREFERENCES (plm-cad-integration-todo
/// D1): state that follows the user, not the machine. A file backend keeps them
/// where it always has; a PLM backend serves them from its per-user store (P5).
///
/// `@pinned` is listed here as what it IS — explorer FOLDER locations, not
/// document identities — so in PLM mode it pins workspace folders (S14), never
/// `part/…/rev/…` keys.
pub const PREFERENCE_KEYS: &[&str] = &[
    SETTINGS_KEY,
    DOCK_LAYOUT_KEY,
    PINNED_KEY,
    FEATURE_PALETTE_DISPLAY_KEY,
    KICAD_LIBRARY_KEY,
    RECENT_DOCUMENTS_KEY,
];

/// The reserved names that never have to leave the machine to be safe: the
/// local-first copy of `@recovery` — a PLM session MIRRORS it to the server
/// after the local write (D1, S1's composition); the local copy is what a
/// network drop cannot take away — and `@plm_import`, which is never
/// mirrored.
///
/// The CAM workbench's user tool library (`panels::cam_library`) is LOCAL
/// too: a preference key is served per user by a PLM, whose server
/// allow-lists the preference names (`BREP_plm` `api::preferences::KEYS`),
/// so a new preference would be refused by every deployed server and the
/// sign-in's preference load fails on the first refused key. The library
/// stays on the machine until the PLM gains the key and the backend
/// tolerates a server that lacks it.
pub const LOCAL_KEYS: &[&str] = &[
    RECOVERY_KEY,
    PLM_IMPORT_KEY,
    PLUGINS_KEY,
    JAVASCRIPT_DRAFT_KEY,
    RECENT_THUMBNAILS_KEY,
    RECENT_LABELS_KEY,
    crate::panels::cam_library::CAM_TOOL_LIBRARY_KEY,
    PART_LIBRARY_KEY,
];

/// Which of the three key spaces a store name belongs to (D1, the round 10
/// answer). Every name is exactly one of them:
///
/// * **Documents** — model documents; the PLM's store routes
///   (`part/<part>/rev/<revision>`), a file path or a browser `/models/...`
///   name on the file backends.
/// * **Preferences** — [`PREFERENCE_KEYS`].
/// * **Local** — [`LOCAL_KEYS`].
///
/// The browser's explorer DIRECTORY rows are none of the three: they belong to
/// the file backends only (a PLM user's folders are the workspace, S14), so they
/// never reach this classifier — see `mirror_store::key_space`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum KeySpace {
    Documents,
    Preferences,
    Local,
}

impl KeySpace {
    /// The key space of a store NAME (what callers pass to
    /// [`ModelStore::read`] / [`ModelStore::write`]).
    pub fn of(name: &str) -> Self {
        if PREFERENCE_KEYS.contains(&name) {
            KeySpace::Preferences
        } else if LOCAL_KEYS.contains(&name) {
            KeySpace::Local
        } else {
            KeySpace::Documents
        }
    }
}

/// How much of a document a store holds right now — the synchronous answer to
/// "can `read` give me this?" that a store with an index-only hydrate owes.
///
/// A store that holds everything it lists (the native filesystem, a browser
/// origin hydrated whole) only ever answers `Absent` or `Resident`. A store
/// hydrated from an INDEX (the mirror's `OnDisk` entries — the PLM catalog is
/// the corpus that needs it) also answers `OnDisk`: the name exists and its
/// size is known, but its bytes are still on the backend, and a `read` of it
/// returns `None` while it asks for them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Residency {
    Absent,
    OnDisk,
    Resident,
}

/// A document as a caller can use it this frame: its bytes, still loading,
/// or not there ([`read_now`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReadNow {
    Ready(String),
    Loading,
    Absent,
}

/// Read `name`, telling "not loaded yet" from "gone".
///
/// Not simply `read` then `residency`: a `read` of an `OnDisk` entry asks the
/// backend for the bytes, and a backend that answers at once (an in-process
/// router, a local cache) lands them INSIDE that read. `read` has already
/// said `None`, and `residency` now says `Resident`. Read naively, that is a
/// document reported missing that is there. So a `None` that turned resident
/// is read again.
pub fn read_now(store: &dyn ModelStore, name: &str) -> ReadNow {
    if let Some(contents) = store.read(name) {
        return ReadNow::Ready(contents);
    }
    match store.residency(name) {
        Residency::Resident => store.read(name).map_or(ReadNow::Absent, ReadNow::Ready),
        Residency::OnDisk => ReadNow::Loading,
        Residency::Absent => ReadNow::Absent,
    }
}

/// A file selected outside the model store. Keeping bytes verbatim allows the
/// same upload channel to carry binary STL as well as text CAD formats.
pub struct ImportedFile {
    pub name: String,
    pub bytes: Vec<u8>,
}

/// One entry exposed to the common in-application filesystem browser.
#[derive(Clone, Debug, PartialEq)]
pub struct BrowserEntry {
    pub name: String,
    pub identity: String,
    pub is_dir: bool,
    /// File size in bytes for the Size column. `None` for directories or where
    /// the backend cannot report it.
    pub size: Option<u64>,
    /// Last-modified time as whole Unix seconds for the Date column. `None` where
    /// unavailable — the browser key/value backends store values, not timestamps.
    pub modified: Option<f64>,
}

/// A quick-access destination for the explorer's left sidebar.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BrowserPlace {
    /// Human label shown in the sidebar (e.g. `"Home"`, `"Models"`, a disk name).
    pub label: String,
    /// The navigable location — pass to [`ModelStore::browser_navigate`].
    pub location: String,
    /// Which built-in glyph the widget draws for this place.
    pub kind: PlaceKind,
}

/// The category of a [`BrowserPlace`], so the widget owns the icon styling.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlaceKind {
    Home,
    Documents,
    Downloads,
    Models,
    Root,
}
// A MODEL is a whole document
// (the engine-owned `HistoryRequest` JSON — one `.nbrep` recipe), and the
// file panel needs to *enumerate*, read, and write NAMED documents, plus (in the
// browser) hand a file to / take a file from the user's real filesystem. The same
// trait also stores reserved application-state blobs. Platform-specific behavior
// remains behind two `#[cfg]`-gated implementations.
//
// The trait is deliberately a **named-document CRUD** (`list` / `read` / `write`
// / `remove`) plus a poll-based **file-interchange** side-channel. That shape is
// exactly what a later **GitHub backend** needs: `list` = a repo directory
// listing, `read` = fetch a file's contents, `write` = create/update (commit)
// a file, `remove` = delete a file — the model name is the path within the repo.
// An async backend (GitHub over HTTP, or the browser File System Access API /
// OPFS whose main-thread API is async) slots in behind the SAME trait by driving
// its request on a background task and surfacing the result through the
// `begin_import` → `take_import` poll pattern used here for uploads, so the
// synchronous panel code never changes. GitHub itself is a deferred follow-up;
// this lands the seam it plugs into.

/// The media type an exported file is handed to the user with, from its own
/// extension.
///
/// A browser download IS its media type: the type on the `Blob` is what decides
/// whether the file opens in a viewer, is offered as a download, or is mailed on
/// correctly — the name alone is a hint. So the two export doors below take it
/// from here rather than each hard-coding one, which is what they used to do
/// (`model/gltf-binary` on everything the byte lane carried, because GLB was the
/// only thing it carried, and `application/octet-stream` on every text export).
///
/// Unknown extensions fall back to `application/octet-stream`, which is the
/// correct "some bytes, download them" answer.
///
/// It is also the type a file is UPLOADED to the PLM with (attachments and
/// workspace files), so a model stored there comes back down as the same
/// opaque bytes and keeps its name.
pub fn media_type(file_name: &str) -> &'static str {
    let extension = std::path::Path::new(file_name)
        .extension()
        .map(|extension| extension.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    match extension.as_str() {
        "pdf" => "application/pdf",
        "svg" => "image/svg+xml",
        "glb" => "model/gltf-binary",
        // The 3MF Consortium's registered type for the package.
        "3mf" => "model/3mf",
        "json" => "application/json",
        // The PCB's fabrication bundle.
        "zip" => "application/zip",
        // A model document is JSON inside, but typed as opaque bytes: a browser
        // that sees a JSON type on a download may "correct" the name to
        // `bracket.nbrep.json`, and the name is the only thing that routes it.
        "nbrep" | "fbrep" | "tbrep" => "application/octet-stream",
        // The CAD text formats. `model/step+zip` is the registered type for a
        // zipped STEP; a plain `.step` file is `model/step`.
        "step" | "stp" => "model/step",
        "iges" | "igs" => "model/iges",
        "x_t" | "xmt_txt" | "p_t" => "model/vnd.parasolid.transmit.text",
        "x_b" | "xmt_bin" | "p_b" => "model/vnd.parasolid.transmit.binary",
        "brep" | "brp" => "model/x-opencascade-brep",
        "fcstd" => "application/x-extension-fcstd",
        "stl" => "model/stl",
        "obj" => "model/obj",
        "dxf" => "image/vnd.dxf",
        "csv" => "text/csv",
        "txt" => "text/plain",
        "md" => "text/markdown",
        "png" => "image/png",
        "jpg" | "jpeg" => "image/jpeg",
        _ => "application/octet-stream",
    }
}

/// Write `bytes` to `path` so that a crash or a full disk mid-save never leaves
/// a short or empty file where the last good one was: a temporary beside
/// `path` (`<name>.<pid>-<n>.tmp`, unique per write, never a sibling's name),
/// written, flushed to disk, then renamed over `path`; on any failure the
/// temporary is removed and `path` is untouched. `secret` creates the
/// temporary owner-only (0600 on unix) from the first byte. The app's one
/// atomic write: model saves, exports, the PLM config/token (I4), and the
/// reserved application files the write-behind lane lands off the UI thread.
#[cfg_attr(target_arch = "wasm32", allow(dead_code))]
pub(crate) fn write_atomic(path: &std::path::Path, bytes: &[u8], secret: bool) -> std::io::Result<()> {
    write_atomic_with(path, bytes, secret, |temp| std::fs::rename(temp, path))
}

fn write_atomic_with(
    path: &std::path::Path,
    bytes: &[u8],
    secret: bool,
    publish: impl FnOnce(&std::path::Path) -> std::io::Result<()>,
) -> std::io::Result<()> {
    use std::io::Write;
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let name = path
        .file_name()
        .ok_or_else(|| std::io::Error::new(std::io::ErrorKind::InvalidInput, "no file name"))?;
    let mut temp_name = name.to_os_string();
    temp_name.push(format!(".{}-{}.tmp", std::process::id(), NEXT.fetch_add(1, Ordering::Relaxed)));
    let temp = path.with_file_name(temp_name);
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create_new(true);
    #[cfg(unix)]
    if secret {
        use std::os::unix::fs::OpenOptionsExt;
        // Created 0600, never chmod-ed down afterwards: there is no instant at
        // which a secret sits in a file another user could open.
        options.mode(0o600);
    }
    #[cfg(not(unix))]
    let _ = secret;
    let mut file = options.open(&temp)?;
    let staged = file.write_all(bytes).and_then(|()| file.sync_all());
    drop(file);
    let written = staged.and_then(|()| publish(&temp));
    if written.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    written
}

#[cfg(any(target_os = "linux", target_os = "macos"))]
pub(crate) fn rename_exclusive(from: &std::path::Path, to: &std::path::Path) -> std::io::Result<()> {
    use rustix::fs::{CWD, RenameFlags, renameat_with};
    renameat_with(CWD, from, CWD, to, RenameFlags::NOREPLACE).map_err(std::io::Error::from)
}

#[cfg(windows)]
pub(crate) fn rename_exclusive(from: &std::path::Path, to: &std::path::Path) -> std::io::Result<()> {
    use std::os::windows::ffi::OsStrExt;
    use windows_sys::Win32::Storage::FileSystem::MoveFileW;
    let wide = |path: &std::path::Path| {
        path.as_os_str()
            .encode_wide()
            .chain(std::iter::once(0))
            .collect::<Vec<_>>()
    };
    let from = wide(from);
    let to = wide(to);
    // Both UTF-16 buffers are terminated and live across the call.
    if unsafe { MoveFileW(from.as_ptr(), to.as_ptr()) } == 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(())
}


/// The application's single persistent-storage abstraction. Reserved application
/// keys and named model documents are read and written through the same methods.
/// All methods take `&self`; mutable backend state lives behind interior mutability.
pub trait ModelStore {
    /// Bounded file management over this host's persistent file store.
    #[cfg(feature = "automation")]
    fn files(&self, _request: &brep_mcp_core::files::Request) -> Result<brep_mcp_core::files::Reply, String> {
        Err("files is unsupported by this store backend".into())
    }
    /// None while persistence is in flight; otherwise the operation's result.
    #[cfg(feature = "automation")]
    fn files_settled(&self, _request: &brep_mcp_core::files::Request) -> Option<Result<(), String>> { Some(Ok(())) }

    /// A short human label of where documents persist, for the panel header
    /// (e.g. `"filesystem: ~/.config/brep-app/models"` or `"browser storage"`).
    fn backend_label(&self) -> String {
        "persistent storage".into()
    }

    /// The names of the documents currently available to **Open** (bare names,
    /// no extension). May be empty on a backend that cannot enumerate — then the
    /// panel falls back to the name field / import.
    fn list(&self) -> Vec<String> {
        Vec::new()
    }

    /// Read a stored document by name, or `None` if absent/unreadable.
    fn read(&self, name: &str) -> Option<String>;

    /// Create or overwrite the document `name` with `contents`. `Err` carries a
    /// message the panel surfaces in its status line.
    fn write(&self, name: &str, contents: &str) -> Result<(), String>;

    /// Delete the document `name` (best-effort; `Ok` if it is already gone).
    fn remove(&self, _name: &str) -> Result<(), String> {
        Ok(())
    }

    /// A monotonic count of this store's MUTATIONS — every `write`, `remove`
    /// and `browser_write` that landed, WHOEVER made it. A read never moves
    /// it; two reads that agree mean nothing was written in between.
    ///
    /// This is a cache-invalidation key, which is why it is REQUIRED rather
    /// than defaulted: a default would let a new backend (the GitHub one this
    /// trait is shaped for) compile while silently never invalidating
    /// anything, which is the failure it exists to stop. The outdated-parts
    /// badge (`panels::update_components`) used to key on the file dialog's
    /// own save counter, which counts Save / Save As / native Save-As and
    /// NOTHING else — so a KiCad re-import (`panels::kicad_bulk::write_part`)
    /// or the explorer's delete row could change a part's source under an open
    /// assembly, move no other generation, and leave the badge dark.
    fn mutation_generation(&self) -> u64;

    /// Whether `name` is absent, listed but not yet loaded, or readable now
    /// (see [`Residency`]). The default answers from `read`, which is exact for
    /// every store that holds what it lists; only an index-hydrated store
    /// overrides it. No caller branches on `OnDisk` yet — it is here so one
    /// CAN tell "not loaded yet" from "gone" without a second store API.
    fn residency(&self, name: &str) -> Residency {
        match self.read(name) {
            Some(_) => Residency::Resident,
            None => Residency::Absent,
        }
    }

    /// What kind of identity `identity` is on THIS store (see
    /// [`DocumentIdentity`] and the enumeration above it). Every file backend
    /// keys by path, so the default never parses: a browser folder named
    /// `part/7/rev` holds a document, not a revision.
    fn identity(&self, identity: &str) -> DocumentIdentity {
        DocumentIdentity::Path(identity.to_string())
    }

    /// The name a person sees for `identity`: the tab title, the name field.
    /// The default is the file rule, `model_display_name`; a PLM store knows
    /// the part number and revision label from its index, which the key alone
    /// does not carry.
    fn display_name(&self, identity: &str) -> String {
        model_display_name(identity)
    }

    /// The identity of `file_name` beside the document `identity` — or `None`
    /// on a store with no folders to be beside (the PLM, where a family member
    /// or a spun-out part is a new part instead, S7 / S9). The default is the
    /// file rule, [`sibling_identity`].
    fn sibling_of(&self, identity: &str, file_name: &str) -> Option<String> {
        Some(sibling_identity(identity, file_name))
    }

    /// The ONE spelling of the document `name` resolves to, as the explorer
    /// spells it (`BrowserEntry::identity`), so two names for one document
    /// compare equal: a bare `bolt` and `/home/u/.config/brep-app/models/bolt.nbrep`
    /// on the desktop, `sub/bolt` and `/models/sub/bolt.nbrep` in the browser.
    ///
    /// The adoption importer (S13) needs it. An assembly's `sourceKey`s are
    /// whatever name the part was inserted by, and the importer must match
    /// each one to the file it walked. The default is `name` unchanged, which
    /// is right for a store with one spelling per document (a PLM store's
    /// revision keys).
    fn canonical_identity(&self, name: &str) -> String {
        name.to_string()
    }

    /// [`Self::canonical_identity`] as a function that outlives the borrow:
    /// what the open documents compare identities with (a tab is named by the
    /// explorer's spelling, a `sourceKey` by whatever the part was inserted
    /// by — `crate::document::live_link`).
    fn canonicalizer(&self) -> Canonicalizer {
        std::rc::Rc::new(str::to_string)
    }

    /// Persistence failures that surfaced AFTER a `write` / `remove` already
    /// returned `Ok` — the price of a WRITE-BEHIND backend (see
    /// `mirror_store`). The app shell drains this once per frame into the toast
    /// overlay, so a save that never reached storage is never silent: the
    /// in-memory copy means nothing is lost mid-session, but the user has to know
    /// it will not survive a reload. Empty on a backend that writes synchronously
    /// (native files), which reports through `write`'s `Err` instead.
    fn take_persistence_errors(&self) -> Vec<String> {
        Vec::new()
    }

    /// The documents (as named to `write`) whose write failed AFTER `write`
    /// returned `Ok`, each once. The frame loop marks their tabs unsaved again:
    /// a Save that never reached the server must not leave a clean tab, or
    /// closing it loses the edit without a question. Empty on a backend that
    /// writes synchronously, whose `write` returns the `Err` itself.
    fn take_failed_writes(&self) -> Vec<String> {
        Vec::new()
    }

    /// The last write of `name` failed after it returned: what [`Self::read`]
    /// gives is this session's, not the backend's. A Save that would skip the
    /// write because the store "already holds" the text must write it.
    fn write_failed(&self, name: &str) -> bool {
        let _ = name;
        false
    }

    /// For a [`Self::write_failed`] key: the content hash of the document the
    /// failed write was based on (empty: unknown).
    fn failed_write_base(&self, name: &str) -> Option<String> {
        let _ = name;
        None
    }

    /// [`Self::write`], but only over the document whose content hash is
    /// `expected` (a PLM revision's `If-Match`): a backend holding a newer one
    /// refuses it, and the failure says so. A store with no such check writes.
    fn write_if(&self, name: &str, contents: &str, expected: &str) -> Result<(), String> {
        let _ = expected;
        self.write(name, contents)
    }

    /// The PLM this session is on, or is configured for and not on (why, when
    /// known): what the Settings PLM tab shows (plan S1 part 3). `None` is the
    /// file-based app, and the tab is absent.
    fn plm_session(&self) -> Option<crate::plm::connection::Session> {
        None
    }

    /// Where this session's PLM server URL is kept: the Settings PLM tab's
    /// Server URL field reads it, in every native session (file or PLM).
    /// `None` where no `plm.json` exists to write — the browser, whose PLM is
    /// the server that serves its page, and the in-memory stores.
    fn plm_url_setting(&self) -> Option<crate::plm::connection::UrlSetting> {
        None
    }

    /// Save the Server URL to `plm.json` as `--plm-configure` does
    /// ([`crate::plm::config::repoint`]: a malformed URL is refused, and a
    /// different server drops this machine's token). A file session that was
    /// on `plm.json` reports the new server from here on (signed out), so the
    /// tab's sign-in reaches it at once; a PLM session stays on its server
    /// until the next start.
    fn save_plm_url(&self, url: &str) -> Result<crate::plm::connection::UrlSaved, String> {
        let _ = url;
        Err("this session keeps no PLM settings".into())
    }

    /// The signed-in PLM client of a session whose store IS the PLM, for the
    /// calls that are not store reads and writes (Generate, spin-out, the
    /// lifecycle verbs). `None` on every file store, and on a PLM configured
    /// but not connected.
    fn plm_client(&self) -> Option<std::rc::Rc<crate::plm::client::PlmClient>> {
        None
    }

    /// The folder this store keeps the machine's application state in (a
    /// desktop file store's `app_dir`), for state that lives beside it rather
    /// than in a record: the part library's cache. `None`: the user's config
    /// folder ([`crate::plm::config::app_config_dir`]).
    fn local_state_dir(&self) -> Option<std::path::PathBuf> {
        None
    }

    /// What the PLM's store index says of revision `key` (`part/…/rev/…`):
    /// its part number, label, lifecycle and lock, as the session last read
    /// them. `None` on every file store and for a key the index does not list.
    /// No request: this is the index the session already holds.
    fn plm_revision(&self, key: &str) -> Option<crate::plm::client::IndexEntry> {
        let _ = key;
        None
    }

    /// This session's checkout of the PLM revision `key` just landed: its
    /// index row reads it as checked out to us now, before the change feed
    /// says so (a Save planned meanwhile must not ask to check it out again).
    /// A no-op on every file store.
    fn note_checked_out(&self, key: &str) {
        let _ = key;
    }

    /// Whether the index row of the PLM revision `key` lists our own last
    /// write of it, with nothing newer listed since: what the change feed
    /// names for it is our own save, which a reader need not read back.
    /// `false` on every file store.
    fn plm_written_by_us(&self, key: &str) -> bool {
        let _ = key;
        false
    }

    /// Bring the held index up to date after the change feed moved: `keys`
    /// are the revisions the feed named, `stale` means it could not say. A
    /// no-op on every file store.
    fn refresh_plm_index(&self, keys: &[String], stale: bool) {
        let _ = (keys, stale);
    }

    /// Remember a document that has already been durably written through a PLM
    /// request. Update the session mirror without issuing a second write.
    fn remember_saved_document(&self, name: &str, contents: &str) {
        let _ = (name, contents);
    }

    /// This machine's own files, browsable, for the file chooser (any file,
    /// any folder): the native file store itself, or the file store a PLM
    /// session keeps beside the server. `None` in the browser, which picks
    /// through [`Self::begin_pick_file`] instead.
    fn local_files(&self) -> Option<&dyn ModelStore> {
        None
    }

    /// The browser's file chooser for ANY file (not the model lane's
    /// `.nbrep` input): the choice arrives later through
    /// [`Self::take_picked_file`], under the file's own name.
    fn begin_pick_file(&self) -> Result<(), String> {
        Err("this platform has no file chooser".into())
    }

    /// The file [`Self::begin_pick_file`]'s chooser delivered, once.
    fn take_picked_file(&self) -> Option<ImportedFile> {
        None
    }

    /// Writes handed to a WRITE-BEHIND backend that have not settled yet,
    /// the desktop's own state files included: the close path and exit wait
    /// for all of them. Always 0 on a backend that writes synchronously.
    fn pending_writes(&self) -> usize {
        0
    }

    /// The part of [`Self::pending_writes`] the status bar's working
    /// indicator names as saving ("Saving to browser storage"): documents and
    /// state on their way to a backend. The desktop's own settings, layout,
    /// recents and recovery files written behind are not a save the user
    /// would recognise, and are left out. Also what a flow waiting for its
    /// save to reach the server (Generate, a PLM follow) counts.
    fn pending_saves(&self) -> usize {
        self.pending_writes()
    }

    /// [`Self::pending_writes`], leaving out the writes of the documents
    /// stored under `names`: what `settle` (MCP `store_writes`) on one
    /// document waits for while other tabs save. A store that cannot tell its
    /// writes apart counts all. The desktop's write-behind state files are
    /// never counted here: everything in the process reads them through the
    /// lane, so no settled state depends on their fsync.
    fn pending_writes_except(&self, names: &[&str]) -> usize {
        let _ = names;
        self.pending_writes()
    }

    // --- common file-browser filesystem --------------------------------------

    /// Current directory shown by the embedded explorer.
    fn browser_location(&self) -> String {
        self.backend_label()
    }

    /// Directories and matching files at the current explorer location.
    /// Directories are never filtered. The default implementation presents the
    /// backend's named model collection as a flat virtual directory.
    fn browser_entries(&self, _extensions: &[&str]) -> Vec<BrowserEntry> {
        self.list()
            .into_iter()
            .map(|name| BrowserEntry {
                identity: name.clone(),
                name,
                is_dir: false,
                size: None,
                modified: None,
            })
            .collect()
    }

    fn browser_enter(&self, _identity: &str) -> Result<(), String> {
        Err("this storage backend has no directories".into())
    }

    fn browser_up(&self) -> Result<(), String> {
        Ok(())
    }

    fn browser_home(&self) -> Result<(), String> {
        Ok(())
    }

    fn browser_root(&self) -> Result<(), String> {
        Ok(())
    }

    /// Navigate the explorer directly to `location` — a value previously returned
    /// by [`Self::browser_location`], a [`BrowserPlace::location`], a breadcrumb
    /// ancestor, or a user-typed path. `Err` if it is not a directory this backend
    /// can browse. Powers the breadcrumb, the sidebar, back/forward, and the
    /// path-edit field. Default: unsupported.
    fn browser_navigate(&self, _location: &str) -> Result<(), String> {
        Err("this storage backend cannot navigate to a path".into())
    }

    /// Quick-access places for the explorer's left sidebar (home, documents, the
    /// models root, disks…). Default: none, and the sidebar hides itself.
    fn browser_places(&self) -> Vec<BrowserPlace> {
        Vec::new()
    }

    /// Create a child directory at the current browser location.
    fn browser_create_dir(&self, _name: &str) -> Result<(), String> {
        Err("this storage backend cannot create directories".into())
    }

    /// Write a filename at the current browser location and return its stable
    /// identity for subsequent plain Save operations.
    fn browser_write(&self, name: &str, contents: &str) -> Result<String, String> {
        self.write(name, contents)?;
        Ok(name.to_string())
    }

    /// Write `contents` under EXACTLY `file_name` (extension kept: no model
    /// extension munging, unlike [`Self::browser_write`]) at the current
    /// browser location, and return the written file's full identity. The
    /// Save-file chooser's door: on desktop every export goes through it once
    /// the user has chosen the folder in the explorer. Default: unsupported —
    /// the browser has no folders to choose and downloads instead
    /// ([`Self::export_file_named_bytes`]).
    fn browser_write_bytes(&self, _file_name: &str, _contents: &[u8]) -> Result<String, String> {
        Err("this storage backend cannot write a file at a location".into())
    }

    /// Atomically publish a file in the selected folder under an unused name.
    fn browser_write_new_bytes(&self, _file_name: &str, _contents: &[u8]) -> Result<String, String> {
        Err("this storage backend cannot publish a new file at a location".into())
    }

    /// Publish a new KiCad project into the selected local directory.
    fn browser_write_kicad_project(
        &self,
        _name: &str,
        _files: &std::collections::BTreeMap<String, String>,
    ) -> Result<String, String> {
        Err("this storage backend cannot publish a KiCad project directory".into())
    }

    /// Publish a new KiCad project archive without replacing an existing file.
    fn browser_write_kicad_archive(&self, _name: &str, _bytes: &[u8]) -> Result<String, String> {
        Err("this storage backend cannot publish a KiCad project archive".into())
    }

    /// Files available to the in-app explorer for a foreign-format import.
    /// Names retain their extension. Browser storage returns none and offers an
    /// Upload button instead; desktop enumerates its application files directory.
    fn list_external_files(&self, _extensions: &[&str]) -> Vec<String> {
        Vec::new()
    }

    /// Read one entry returned by [`Self::list_external_files`].
    fn read_external_file(&self, _name: &str) -> Option<Vec<u8>> {
        None
    }

    /// Read an optional companion file. A missing file is an ordinary
    /// result, while an existing file that cannot be read is an error.
    fn read_optional_external_file(&self, name: &str) -> Result<Option<Vec<u8>>, String> {
        Ok(self.read_external_file(name))
    }

    // --- real-file interchange (the platform "fallback") ----------------------
    // The browser cannot silently write to an arbitrary path; these methods let
    // it move a document to/from the user's real filesystem. Desktop instead
    // browses and writes its application files directory directly.

    /// Whether this backend can exchange files with the user's real filesystem
    /// (browser download+upload). The panel shows the Upload affordance only when
    /// this is `true`.
    fn supports_file_interchange(&self) -> bool {
        false
    }

    /// Hand `contents` to the user as a file named after `name` (browser: a
    /// download; native w/ dialog: a Save-As). Returns the saved document's
    /// identity — the full path the user chose on native (so the caller can
    /// re-save straight to it), the bare download name on the web — or `None`
    /// when the user cancelled. No-op (`None`) by default.
    fn export_file(&self, name: &str, contents: &str) -> Result<Option<String>, String> {
        let _ = (name, contents);
        Ok(None)
    }

    /// Begin importing a real file — opens the platform picker. The result is
    /// retrieved later via [`Self::take_import`] (upload/read is async in the
    /// browser). No-op by default.
    fn begin_import(&self) -> Result<(), String> {
        Ok(())
    }

    /// Poll for a completed import, consuming it.
    /// `None` until a `begin_import` finishes. Default: never any.
    fn take_import(&self) -> Option<ImportedFile> {
        None
    }

    // --- format-typed interchange (CAD / mesh) --------------------------------
    // The model lanes above trade the `.nbrep` recipe; import/export of a
    // foreign format (STEP text, ASCII STL) needs a DIFFERENT picker filter and
    // must NOT mangle the file extension. These two methods add that lane while
    // leaving the model lanes byte-for-byte. They share the SAME `take_import`
    // pickup channel — the panel routes the result by its filename extension.

    /// Begin importing a real file behind a specific picker `filter` (a human
    /// label + dot-less extensions, e.g. `("STEP", &["step","stp"])`). The chosen
    /// file's contents + its FULL name (extension preserved, so the panel can
    /// route it) arrive via [`Self::take_import`]. Default: reuse [`Self::begin_import`].
    fn begin_import_filtered(&self, _filter: (&str, &[&str])) -> Result<(), String> {
        self.begin_import()
    }

    /// Hand `contents` to the user under EXACTLY `file_name` (extension included,
    /// no model-extension munging) — the Save-As / download for a foreign export
    /// format. The file's media type comes from its extension
    /// ([`media_type`]). Default no-op (interchange unsupported).
    fn export_file_named(&self, _file_name: &str, _contents: &str) -> Result<(), String> {
        Ok(())
    }

    /// [`Self::export_file_named`] for a BINARY format (GLB, a sheet PDF). Every
    /// text export could go through this one — text is bytes — but the text
    /// method stays because the browser's `Blob` takes a string directly and
    /// routing UTF-8 through a `Uint8Array` for every STEP file would be a copy
    /// for nothing. Both lanes type the file the same way, from its extension,
    /// so which lane an export takes is a question about copies and never about
    /// what the user receives. Default no-op, like its text sibling.
    fn export_file_named_bytes(&self, _file_name: &str, _contents: &[u8]) -> Result<(), String> {
        Ok(())
    }
}

/// Construct the platform's one persistent store for application state and models.
/// A native file store rooted at `dir` — the seam an automation host uses to
/// keep a session's settings, autosave and recovery blob out of the user's
/// own config directory.
///
/// Laid out the way the SHIPPED app lays out its own config directory: models
/// in `<dir>/models`, reserved application state beside them in `<dir>`. A
/// session whose store collapsed the two would show the app its own
/// `dock_layout.json` and `recovery.json` as documents in the Open dialog —
/// rows a user never sees, in the one place automation exists to drive.
///
/// A `plm.json` in `dir` (what the test-mcp PLM fixture writes) makes the
/// session a PLM session instead: see [`boot_native_store`]. Only the files
/// count here — never `BREP_PLM_URL` — so a host's own environment cannot leak
/// into a session it isolated. No `plm.json` is exactly the file store of
/// before the PLM existed.
#[cfg(not(target_arch = "wasm32"))]
pub fn native_store_at(dir: std::path::PathBuf) -> Box<dyn ModelStore> {
    match crate::plm::config::resolve(&dir, &|_| None, &Default::default()) {
        Ok(None) => Box::new(native_model::FileModelStore::rooted_at(dir)),
        Ok(Some(config)) => boot_native_store(dir, config),
        Err(e) => file_store_with_notice(dir, format!("PLM config: {e}")),
    }
}

/// The file store at `root`, saying on its first frame why it is not the PLM.
#[cfg(not(target_arch = "wasm32"))]
pub fn file_store_with_notice(root: std::path::PathBuf, reason: String) -> Box<dyn ModelStore> {
    Box::new(
        native_model::FileModelStore::rooted_at(root)
            .with_notice(format!("{reason} — this session uses the file stores"))
            .with_plm_reason(reason),
    )
}

#[cfg(not(target_arch = "wasm32"))]
pub use native_boot::{boot_native_store, check_native_plm, start_native_boot, NativeFileBackend, PendingBoot, BOOT_TIMEOUT};

pub fn default_model_store() -> Box<dyn ModelStore> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        Box::new(native_model::FileModelStore::new())
    }
    #[cfg(target_arch = "wasm32")]
    {
        // Already built and HYDRATED by [`hydrate_web_store`] inside the async
        // wasm entry point, so this is a hand-off, not a construction.
        web_model::take_boot_store()
    }
}

/// Desktop: [`default_model_store`] writing its documents on the caller, for a
/// worker thread that must know a document is on disk before it records it
/// as done (the KiCad bulk sweep's ledger).
#[cfg(not(target_arch = "wasm32"))]
pub fn in_line_model_store() -> Box<dyn ModelStore> {
    Box::new(native_model::FileModelStore::new().in_line())
}

/// wasm: bring up browser persistence and pull the whole key space into memory.
/// MUST be awaited before `eframe::WebRunner::start`, because everything
/// downstream of it — [`default_model_store`], every `read` in `BrepApp::new` and
/// in the frame loop — is synchronous and assumes a complete mirror.
#[cfg(target_arch = "wasm32")]
pub async fn hydrate_web_store() {
    web_model::hydrate().await;
}

/// wasm: wake the reactive frame loop when an async file upload completes (see
/// [`web_model::set_repaint_ctx`]). Re-exported here so the app shell reaches it
/// as `store::set_repaint_ctx` without knowing the platform module.
#[cfg(target_arch = "wasm32")]
pub use web_model::set_repaint_ctx;

#[cfg(all(target_arch = "wasm32", feature = "mcp"))]
pub(crate) use web_model::download_bytes;

/// Ask for a frame from anywhere, any thread: an async answer has landed that
/// the frame loop should pick up. Browser: the egui context registered at boot.
/// Native: the PLM executor's wake hook (the frame loop's `request_repaint`).
pub(crate) fn wake_ui() {
    #[cfg(target_arch = "wasm32")]
    web_model::wake_frame_loop();
    #[cfg(not(target_arch = "wasm32"))]
    crate::plm::native::request_wake();
}

/// Desktop: block until the files written behind (the reserved application
/// files `@settings`, `@dock_layout`, `@recovery`, ..., documents and exports)
/// are on disk, or `limit` passed; `true` when every write queued before the call has landed. Called once the window has closed,
/// and by tests that read those files from disk. Never from the frame.
#[cfg(not(target_arch = "wasm32"))]
pub fn flush_writes(limit: std::time::Duration) -> bool {
    native_model::write_behind::flush(limit)
}

/// Desktop: whether a write (or removal) of `path` is still on its way to the disk.
#[cfg(not(target_arch = "wasm32"))]
pub fn write_pending(path: &std::path::Path) -> bool {
    native_model::write_behind::pending_put(path).is_some()
}

/// Desktop: block until the write of `path` queued so far has landed, or
/// `limit` passed; `true` when nothing is pending for it. For a reader of
/// that file behind the store, off the frame (a streamed download).
#[cfg(not(target_arch = "wasm32"))]
pub fn wait_for_write(path: &std::path::Path, limit: std::time::Duration) -> bool {
    native_model::write_behind::landed(path, limit)
}

/// Run a background task (a PLM request, a store write, a thumbnail upload) and
/// wake the frame loop whenever it makes progress. The app repaints only on
/// input and explicit requests, so an answer that lands while the user is not
/// moving the mouse is otherwise not shown, and a step that waits for the next
/// frame does not run, until they do. Natively the PLM executor's waker already
/// wakes the loop; in the browser the task is wrapped so each poll (after the
/// I/O it was waiting on) requests a repaint.
pub(crate) fn spawn_waking(task: impl std::future::Future<Output = ()> + 'static) {
    #[cfg(target_arch = "wasm32")]
    wasm_bindgen_futures::spawn_local(web_model::WakeOnPoll(Box::pin(task)));
    #[cfg(not(target_arch = "wasm32"))]
    crate::plm::native::spawn(task);
}

/// The document extension for a model recipe (`<name>.nbrep`) — the NORMAL
/// part's. A bare name with no class extension means this one; a family
/// (`.fbrep`) or template (`.tbrep`) keeps its extension in its name, so its
/// class survives every round trip (see [`crate::document_class`]).
pub const MODEL_EXT: &str = ".nbrep";

/// Every model document extension, dot-less, for the explorer's filters.
pub const MODEL_EXTENSIONS: &[&str] = &["nbrep", "fbrep", "tbrep"];

/// A document file name with its class extension made lowercase, and
/// `.nbrep` added when it has none: `Bolt` -> `Bolt.nbrep`,
/// `Bolt.FBREP` -> `Bolt.fbrep`.
pub fn model_file_name(name: &str) -> String {
    let class = crate::document_class::DocumentClass::of_name(name).unwrap_or_default();
    class.file_name(name)
}

// --- Desktop: the PLM session store ---------------------------------------------
/// The native half of plan S2: the mirror over a remote backend, hydrated
/// before the first frame, exactly as the wasm entry point hydrates IndexedDB
/// before `WebRunner::start`. Built ONLY when a PLM is configured; the
/// file-based app never reaches this module.
#[cfg(not(target_arch = "wasm32"))]
mod native_boot {
    use super::mirror_store::{BackendFuture, MirrorStore, StoreBackend, DIR_PREFIX, PREFIX};
    use super::native_model::FileModelStore;
    use super::{BrowserEntry, BrowserPlace, ModelStore, Residency};
    use crate::plm::config::PlmConfig;
    use crate::plm::PlmFuture;
    use std::path::{Path, PathBuf};
    use std::rc::Rc;

    /// How long the boot waits for sign-in and the index before giving up and
    /// starting on the file stores. The window is blank while it waits, so this
    /// is a bound on a hung server, not an expected duration.
    pub const BOOT_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(20);

    /// Every reserved name this backend stores: exactly the user's preferences
    /// and the machine's local keys (D1's split, `PREFERENCE_KEYS` ∪
    /// `LOCAL_KEYS`). DERIVED, not listed: a hand-kept copy once lacked
    /// `@plm_import`, and every PLM session refused to keep its import ledger.
    fn reserved() -> impl Iterator<Item = &'static str> {
        super::PREFERENCE_KEYS.iter().chain(super::LOCAL_KEYS).copied()
    }

    /// A `StoreBackend` over the native file store: the mirror's keys mapped
    /// back to the names `FileModelStore` has always used, so `@recovery` lands
    /// in `<root>/recovery.json` in a PLM session exactly as it does in a file
    /// session. It is the PLM session's LOCAL key space (D1: the local-first
    /// copy of `@recovery`), handed to the PLM client to compose.
    ///
    /// Every call is answered with a resolved future. Documents are written
    /// synchronously (`FileModelStore::in_line`); the reserved keys are handed to the file store's
    /// write-behind lane, which keeps the newest value per file and lands
    /// writes of one key in call order, so `orders_writes_per_key` holds.
    pub struct NativeFileBackend {
        files: FileModelStore,
    }

    impl NativeFileBackend {
        pub fn rooted_at(root: PathBuf) -> Self {
            Self { files: FileModelStore::rooted_at(root).in_line() }
        }

        /// The store name a mirror key stands for; `None` for an explorer
        /// directory row, which this backend does not hold.
        fn name_of(key: &str) -> Option<String> {
            if let Some(name) = reserved().find(|name| MirrorStore::key(name) == key) {
                return Some(name.to_string());
            }
            if key.starts_with(DIR_PREFIX) {
                return None;
            }
            key.strip_prefix(PREFIX).map(str::to_string)
        }
    }

    fn ready<T: 'static>(value: Result<T, String>) -> BackendFuture<T> {
        Box::pin(std::future::ready(value))
    }

    impl StoreBackend for NativeFileBackend {
        fn label(&self) -> String {
            self.files.backend_label()
        }

        fn load_all(&self) -> BackendFuture<Vec<(String, String)>> {
            let reserved = reserved().map(|name| name.to_string());
            let documents = self.files.list();
            let all = reserved
                .chain(documents)
                .filter_map(|name| self.files.read(&name).map(|value| (MirrorStore::key(&name), value)))
                .collect();
            ready(Ok(all))
        }

        fn orders_writes_per_key(&self) -> bool {
            true
        }

        fn get(&self, key: &str) -> BackendFuture<Option<String>> {
            ready(Ok(Self::name_of(key).and_then(|name| self.files.read(&name))))
        }

        fn put(&self, key: &str, value: &str) -> BackendFuture<()> {
            ready(match Self::name_of(key) {
                Some(name) => self.files.write(&name, value),
                None => Err(format!("{key}: the local store keeps no explorer folders")),
            })
        }

        fn delete(&self, key: &str) -> BackendFuture<()> {
            ready(match Self::name_of(key) {
                Some(name) => self.files.remove(&name),
                None => Ok(()),
            })
        }
    }

    /// Connect to the configured PLM: sign in, check versions, and hand back
    /// the composed backend (documents and preferences on the server, `local`
    /// on this machine): S1's `plm::client::open_session`. A refusal is a
    /// sentence, and the session starts on the file stores saying it.
    fn plm_connect(config: PlmConfig, local: Rc<dyn StoreBackend>) -> PlmFuture<Rc<dyn StoreBackend>> {
        crate::plm::client::open_session(config, local)
    }

    /// The session store for a configured PLM, hydrated before this returns.
    /// Any failure — refused sign-in, a version the server does not serve, an
    /// index that will not load, no answer within [`BOOT_TIMEOUT`] — starts the
    /// session on the file stores at `root` instead, saying why on the first
    /// frame. A PLM never makes the app fail to start.
    pub fn boot_native_store(root: PathBuf, config: PlmConfig) -> Box<dyn ModelStore> {
        let (url, source) = (config.url.clone(), config.url_source);
        let booted = boot_with(&root, config, plm_connect, BOOT_TIMEOUT);
        boot_outcome(root, url, source, booted)
    }

    /// What a boot ends in: the PLM session, or the file stores at `root`
    /// saying why on the first frame.
    fn boot_outcome(
        root: PathBuf,
        url: String,
        source: crate::plm::config::Source,
        booted: Result<NativeMirrorStore, String>,
    ) -> Box<dyn ModelStore> {
        match booted {
            Ok(store) => Box::new(store),
            Err(reason) => {
                let reason = format!("PLM at {url}: {reason}");
                Box::new(
                    FileModelStore::rooted_at(root)
                        .with_plm_launch(url, source)
                        .with_notice(format!("{reason} — this session uses the file stores"))
                        .with_plm_reason(reason),
                )
            }
        }
    }

    /// [`boot_native_store`] without blocking the frame (the PLM tab's
    /// Connect now): the sign-in and the index load run on the frame loop's
    /// executor, each phase bounded by [`BOOT_TIMEOUT`] as at start, and the
    /// frame takes the store from [`PendingBoot::poll`] once the boot ends.
    pub fn start_native_boot(root: PathBuf, config: PlmConfig) -> PendingBoot {
        start_boot_with(root, config, plm_connect, BOOT_TIMEOUT)
    }

    /// A boot [`start_native_boot`] began, still on its way.
    pub struct PendingBoot {
        state: Rc<std::cell::RefCell<BootState>>,
        task: crate::plm::native::Abort,
        root: PathBuf,
        url: String,
        source: crate::plm::config::Source,
        timeout: std::time::Duration,
    }

    struct BootState {
        /// When the phase now waiting (sign-in, then the index) began.
        phase_since: std::time::Instant,
        booted: Option<Result<NativeMirrorStore, String>>,
    }

    impl PendingBoot {
        /// The store once the boot has ended, as [`boot_native_store`] would
        /// have returned it (a refusal or a phase past its limit gives the file
        /// stores saying why); `None` while it is still waiting. A phase past
        /// its limit drops the boot's task.
        pub fn poll(&mut self) -> Option<Box<dyn ModelStore>> {
            let finished = self.state.borrow_mut().booted.take();
            let booted = match finished {
                Some(booted) => booted,
                None if self.state.borrow().phase_since.elapsed() > self.timeout => {
                    self.task.abort();
                    Err(format!("no answer within {} s", self.timeout.as_secs()))
                }
                None => return None,
            };
            Some(boot_outcome(self.root.clone(), self.url.clone(), self.source, booted))
        }
    }

    /// [`start_native_boot`] with the connector and the time limit passed in.
    pub(super) fn start_boot_with(
        root: PathBuf,
        config: PlmConfig,
        connect: impl FnOnce(PlmConfig, Rc<dyn StoreBackend>) -> PlmFuture<Rc<dyn StoreBackend>>,
        timeout: std::time::Duration,
    ) -> PendingBoot {
        let (url, source) = (config.url.clone(), config.url_source);
        let (files, local) = boot_parts(&root, &config);
        let state = Rc::new(std::cell::RefCell::new(BootState { phase_since: std::time::Instant::now(), booted: None }));
        let theirs = state.clone();
        let connecting = connect(config, local);
        let task = crate::plm::native::spawn_abortable(async move {
            let booted = async {
                let backend = connecting.await?;
                theirs.borrow_mut().phase_since = std::time::Instant::now();
                let entries = backend.load_index().await.map_err(|e| format!("the store index would not load ({e})"))?;
                Ok::<_, String>(mirror_of(backend, entries, files))
            }
            .await;
            theirs.borrow_mut().booted = Some(booted);
        });
        PendingBoot { state, task, root, url, source, timeout }
    }

    /// The two stores every boot starts from: the session's real-file lane and
    /// the local backend the PLM connector keeps this machine's keys in.
    fn boot_parts(root: &Path, config: &PlmConfig) -> (FileModelStore, Rc<dyn StoreBackend>) {
        let files = FileModelStore::rooted_at(root.to_path_buf()).with_plm_launch(config.url.clone(), config.url_source);
        let local: Rc<dyn StoreBackend> = Rc::new(NativeFileBackend::rooted_at(root.to_path_buf()));
        (files, local)
    }

    /// The PLM session store around a connected backend and its index.
    fn mirror_of(backend: Rc<dyn StoreBackend>, entries: Vec<(String, super::mirror_store::Entry)>, files: FileModelStore) -> NativeMirrorStore {
        let wake: Rc<dyn Fn()> = Rc::new(crate::plm::native::request_wake);
        let core = MirrorStore::from_index(backend, entries, Some(wake));
        NativeMirrorStore { core, files }
    }

    /// `brep-app --plm-check`: the boot's own sign-in and version check, and
    /// nothing else — no index, no store.
    pub fn check_native_plm(root: PathBuf, config: PlmConfig) -> Result<(), String> {
        let local: Rc<dyn StoreBackend> = Rc::new(NativeFileBackend::rooted_at(root));
        crate::plm::native::block_on_for(plm_connect(config, local), BOOT_TIMEOUT)
            .ok_or_else(|| format!("no answer within {} s", BOOT_TIMEOUT.as_secs()))?
            .map(|_| ())
    }

    /// [`boot_native_store`] with the connector and the time limit passed in,
    /// so a test can boot against a backend of its own.
    pub(super) fn boot_with(
        root: &Path,
        config: PlmConfig,
        connect: impl FnOnce(PlmConfig, Rc<dyn StoreBackend>) -> PlmFuture<Rc<dyn StoreBackend>>,
        timeout: std::time::Duration,
    ) -> Result<NativeMirrorStore, String> {
        use crate::plm::native::block_on_for;
        let late = || format!("no answer within {} s", timeout.as_secs());
        let (files, local) = boot_parts(root, &config);
        let backend = block_on_for(connect(config, local), timeout).ok_or_else(late)??;
        // The index, not the documents: a catalog of thousands of parts must
        // not load at boot or stream into memory behind the first frame.
        // Document bodies remain OnDisk until read on demand.
        let entries = block_on_for(backend.load_index(), timeout)
            .ok_or_else(late)?
            .map_err(|e| format!("the store index would not load ({e})"))?;
        Ok(mirror_of(backend, entries, files))
    }

    /// The native PLM session store: the mirror (every CRUD and explorer
    /// method) plus this machine's real-file lane — a STEP or PDF export still
    /// lands in `<root>/models` and an external file is still read from disk,
    /// as in a file session.
    pub(super) struct NativeMirrorStore {
        pub(super) core: MirrorStore,
        files: FileModelStore,
    }

    impl ModelStore for NativeMirrorStore {
        #[cfg(feature = "automation")]
        fn files(&self, request: &brep_mcp_core::files::Request) -> Result<brep_mcp_core::files::Reply, String> { self.files.files(request) }

        // --- delegated to the mirror ------------------------------------------
        fn backend_label(&self) -> String {
            self.core.backend_label()
        }
        fn plm_client(&self) -> Option<std::rc::Rc<crate::plm::client::PlmClient>> {
            self.core.plm_client()
        }
        fn plm_revision(&self, key: &str) -> Option<crate::plm::client::IndexEntry> {
            self.core.plm_revision(key)
        }
        fn note_checked_out(&self, key: &str) {
            self.core.note_checked_out(key)
        }
        fn plm_written_by_us(&self, key: &str) -> bool {
            self.core.plm_written_by_us(key)
        }
        fn refresh_plm_index(&self, keys: &[String], stale: bool) {
            self.core.refresh_plm_index(keys, stale)
        }
        fn remember_saved_document(&self, name: &str, contents: &str) {
            self.core.remember_saved_document(name, contents)
        }
        fn list(&self) -> Vec<String> {
            self.core.list()
        }
        fn read(&self, name: &str) -> Option<String> {
            self.core.read(name)
        }
        fn residency(&self, name: &str) -> Residency {
            self.core.residency(name)
        }
        fn canonical_identity(&self, name: &str) -> String {
            self.core.canonical_identity(name)
        }
        fn canonicalizer(&self) -> super::Canonicalizer {
            self.core.canonicalizer()
        }
        fn write(&self, name: &str, contents: &str) -> Result<(), String> {
            self.core.write(name, contents)
        }
        fn remove(&self, name: &str) -> Result<(), String> {
            self.core.remove(name)
        }
        fn mutation_generation(&self) -> u64 {
            self.core.mutation_generation()
        }
        // The native queue these failures come from is run by the frame loop
        // itself (`BrepApp::ui`'s first line), not here: a store call behind an
        // early return would stall it.
        fn take_persistence_errors(&self) -> Vec<String> {
            let mut errors = self.core.take_persistence_errors();
            // This machine's local files (`@recovery`, `@plm_import`, ...)
            // are written behind by the file lane; their failures land here.
            errors.extend(super::native_model::write_behind::take_errors(self.files.root()));
            errors
        }
        fn take_failed_writes(&self) -> Vec<String> {
            self.core.take_failed_writes()
        }
        fn write_failed(&self, name: &str) -> bool {
            self.core.write_failed(name)
        }
        fn failed_write_base(&self, name: &str) -> Option<String> {
            self.core.failed_write_base(name)
        }
        fn write_if(&self, name: &str, contents: &str, expected: &str) -> Result<(), String> {
            self.core.write_if(name, contents, expected)
        }
        fn plm_session(&self) -> Option<crate::plm::connection::Session> {
            use crate::plm::connection::{parse_label, Keep, Session, Status};
            let (url, username) = parse_label(&self.core.backend_label())?;
            Some(Session { status: Status::Connected { url, username }, keep: Keep::Files(self.files.root().to_path_buf()) })
        }
        // The URL lives in the local file lane: `files` was told this
        // launch's URL and where it came from.
        fn plm_url_setting(&self) -> Option<crate::plm::connection::UrlSetting> {
            self.files.plm_url_setting()
        }
        fn save_plm_url(&self, url: &str) -> Result<crate::plm::connection::UrlSaved, String> {
            self.files.save_plm_url(url)
        }
        fn pending_writes(&self) -> usize {
            // The server's writes, plus the local files still being written
            // behind (the close path must wait for `@recovery` too).
            self.core.pending_writes() + super::native_model::write_behind::count(self.files.root())
        }
        fn pending_saves(&self) -> usize {
            self.core.pending_writes()
        }
        fn pending_writes_except(&self, names: &[&str]) -> usize {
            self.core.pending_writes_except(names)
        }
        fn browser_location(&self) -> String {
            self.core.browser_location()
        }
        fn browser_entries(&self, extensions: &[&str]) -> Vec<BrowserEntry> {
            self.core.browser_entries(extensions)
        }
        fn browser_enter(&self, identity: &str) -> Result<(), String> {
            self.core.browser_enter(identity)
        }
        fn browser_up(&self) -> Result<(), String> {
            self.core.browser_up()
        }
        fn browser_home(&self) -> Result<(), String> {
            self.core.browser_home()
        }
        fn browser_root(&self) -> Result<(), String> {
            self.core.browser_root()
        }
        fn browser_navigate(&self, location: &str) -> Result<(), String> {
            self.core.browser_navigate(location)
        }
        fn browser_places(&self) -> Vec<BrowserPlace> {
            self.core.browser_places()
        }
        fn browser_create_dir(&self, name: &str) -> Result<(), String> {
            self.core.browser_create_dir(name)
        }
        fn browser_write(&self, name: &str, contents: &str) -> Result<String, String> {
            self.core.browser_write(name, contents)
        }
        // The Save-file chooser browses the LOCAL files (`local_files`), so a
        // write at its location is the file store's; delegated like its
        // export siblings below rather than to the PLM's document mirror.
        fn browser_write_bytes(&self, file_name: &str, contents: &[u8]) -> Result<String, String> {
            self.files.browser_write_bytes(file_name, contents)
        }

        // --- this machine's real files ----------------------------------------
        fn local_files(&self) -> Option<&dyn ModelStore> {
            Some(&self.files)
        }
        fn list_external_files(&self, extensions: &[&str]) -> Vec<String> {
            self.files.list_external_files(extensions)
        }
        fn read_external_file(&self, name: &str) -> Option<Vec<u8>> {
            self.files.read_external_file(name)
        }
        fn read_optional_external_file(&self, name: &str) -> Result<Option<Vec<u8>>, String> {
            self.files.read_optional_external_file(name)
        }
        fn export_file_named(&self, file_name: &str, contents: &str) -> Result<(), String> {
            self.files.export_file_named(file_name, contents)
        }
        fn export_file_named_bytes(&self, file_name: &str, contents: &[u8]) -> Result<(), String> {
            self.files.export_file_named_bytes(file_name, contents)
        }
    }

}






// --- Document identity -----------------------------------------------------------
//
// A document's IDENTITY is the raw string the app keys it by: the name handed
// to `read` / `write`, kept on the open tab, and copied into everything that
// has to find the document again. On the file backends it is a path (native),
// a `/models/...` path (browser) or a bare name (the models folder). On a PLM
// store it is `part/<part id>/rev/<revision id>` — always a concrete revision,
// since the CAD app has no floating occurrences (D3).
//
// Every place the app keys a document by identity (plm-cad-integration-todo
// S0, enumerated 2026-09-25 by grep, not recalled):
//
// MINTED (a new identity comes into being):
//  1. `BrowserEntry.identity` — `browser_entries` rows; `browser_write`'s
//     return value (Save As, the STEP-to-part lane `panels/step_parts.rs`).
//  2. `Document::name` (`document.rs`) — the open tab's identity, set by Open
//     / Save / Save As (`panels/file.rs` `save_to`, `save_as`, the open path)
//     and by recovery. The ROOT: items 3 and 5 are copies of it.
//  3. The recovery blob's per-entry `name` (`recovery.rs` `RecoveryEntry`),
//     copied from `Document::name`, read back by `already_saved` and restored
//     onto the tab.
//  4. `sibling_identity` — a document beside another: a family's members
//     (`family_table.rs` `member_identity`, `generate_family`'s
//     `file_name_of`) and a spun-out part (`panels/file.rs`
//     `spin_out_target`). There are no folders on a PLM store: S7 / S9
//     replace these with a new part.
//  5. The ACOMP occurrence chain's `sourceKey` — `partsLibrary.<part>.sourceKey`
//     in an assembly document, written at insert (`panels/file.rs`
//     `insert_component_document`, `panels/step_parts.rs`) from the part's
//     identity; RESOLVED by `store.read(sourceKey)` in
//     `panels/update_components.rs`, `panels/parts_library.rs`
//     (`write_through`), `panels/component_actions.rs` (`part_source_key`,
//     Edit Part), `panels/bom.rs`, `panels/ecad_parts.rs` (open requests) and
//     `app.rs`. S13 rewrites file-path sourceKeys to revision keys.
//
// DERIVED (read off an identity's shape):
//  6. `model_display_name` (tab title, name field, duplicate-open check in
//     `panels/file.rs` `name_is_free`), `file_name_of`, and
//     `DocumentClass::of_name` (a document's class from its EXTENSION) — a
//     revision key has neither a file name nor an extension; on a PLM store
//     the class comes from the index (P3 / S7).
//
// NOT identities, though the plan's first draft listed them:
//  * `@pinned` holds explorer FOLDER locations, never documents — in PLM mode
//    it pins workspace folders (S14) and stays a Preferences key.
// `@recent_documents` holds document identities in most-recent-first order;
// it is a user preference and opens through the same file-dialog door.
//
// The seam: `ModelStore::identity`, `ModelStore::display_name` and
// `ModelStore::sibling_of`, whose defaults are exactly the path rules below,
// so a file backend is unchanged and a PLM backend supplies its own.

/// [`ModelStore::canonicalizer`]'s answer.
pub type Canonicalizer = std::rc::Rc<dyn Fn(&str) -> String>;

/// A document identity read for its shape — see the enumeration above.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DocumentIdentity {
    /// A native path, a browser `/models/...` path, or a bare name.
    Path(String),
    /// A PLM document key, `part/<part id>/rev/<revision id>`.
    Revision { part: String, revision: String },
}

impl DocumentIdentity {
    /// Read `key` as a PLM revision key — `part/<id>/rev/<id>`, both halves
    /// non-empty and slash-free, the same split the server's store routes make.
    ///
    /// Only a PLM-backed store may call this on its identities: the SHAPE is
    /// not proof, since a browser document at `models/part/7/rev/3.nbrep`
    /// lists as `part/7/rev/3`. That is why the file backends never parse.
    pub fn parse_revision_key(key: &str) -> Option<Self> {
        match key.split('/').collect::<Vec<_>>().as_slice() {
            ["part", part, "rev", revision] if !part.is_empty() && !revision.is_empty() => {
                Some(DocumentIdentity::Revision {
                    part: crate::plm::identity::unsegment(part)?,
                    revision: crate::plm::identity::unsegment(revision)?,
                })
            }
            _ => None,
        }
    }

    /// The raw string this identity is keyed by.
    pub fn key(&self) -> String {
        match self {
            DocumentIdentity::Path(path) => path.clone(),
            DocumentIdentity::Revision { part, revision } => crate::plm::identity::document_key(part, revision),
        }
    }
}

/// The identity of the file `file_name` in the same folder as the document
/// `identity`: a native path, a browser `/models/...` path, or — for a
/// document known only by a bare name — the bare `file_name`, which both
/// stores resolve into their models folder.
pub fn sibling_identity(identity: &str, file_name: &str) -> String {
    match identity.rfind(['/', '\\']) {
        Some(cut) => format!("{}{file_name}", &identity[..=cut]),
        None => file_name.to_string(),
    }
}

/// The last path component of a document identity (`/a/b/bolt.fbrep` ->
/// `bolt.fbrep`), extension kept.
pub fn file_name_of(identity: &str) -> String {
    identity.rsplit(['/', '\\']).next().unwrap_or(identity).to_string()
}

/// Strip the model extension (and any directory) from a filename to get the
/// bare display name — shared by both platform impls (and the file panel, which
/// shows the bare name while keeping the raw identity for re-saves).
pub(crate) fn model_display_name(file_name: &str) -> String {
    let base = file_name
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or(file_name);
    // Only the NORMAL extension is implied: a family or template keeps its
    // extension in its name, which is what carries its class.
    match crate::document_class::DocumentClass::of_name(base) {
        Some(crate::document_class::DocumentClass::Normal) => {
            crate::document_class::strip_class_extension(base).to_string()
        }
        _ => base.to_string(),
    }
}

// --- Desktop: application models/files directory -------------------------------
#[cfg(not(target_arch = "wasm32"))]
mod native_model {
    use super::{
        model_display_name, BrowserEntry, BrowserPlace, ModelStore, PlaceKind, Residency, DOCK_LAYOUT_KEY,
        FEATURE_PALETTE_DISPLAY_KEY, KICAD_LIBRARY_KEY, PINNED_KEY, PLM_IMPORT_KEY, RECOVERY_KEY,
        SETTINGS_KEY,
    };
    use std::cell::{Cell, RefCell};
    use std::path::{Path, PathBuf};

    /// Persist models as `<config>/brep-app/models/<name>.nbrep` and reserved
    /// application state as files under `<config>/brep-app`. Enumerable (for the
    /// Open list) and unit-testable without a display.
    ///
    /// Open, Save As, import, and export are all driven by the application's
    /// common egui explorer; no OS-native dialog is involved.
    /// The PLM a config root names (D5's files only: what this machine keeps),
    /// as "not connected, reason unknown". A file that cannot be read is
    /// reported the same way, with the reason.
    fn configured_plm(root: &std::path::Path) -> Option<crate::plm::connection::Session> {
        use crate::plm::connection::{Keep, Session, Status};
        let status = match crate::plm::config::resolve(root, &|_| None, &Default::default()) {
            Ok(None) => return None,
            Ok(Some(config)) => Status::NotConnected { url: config.url, reason: None },
            Err(e) if root.join("plm.json").exists() => Status::NotConnected { url: String::new(), reason: Some(e) },
            Err(_) => return None,
        };
        Some(Session { status, keep: Keep::Files(root.to_path_buf()) })
    }

    /// The write-behind lane: every file the native store writes for the UI
    /// thread — the reserved application files (settings, dock layout,
    /// recovery blob, recents, ...), a document's Save, a Save into an
    /// explorer folder and an export. The store hands the bytes here and
    /// returns, and a writer thread per directory (started on demand, gone
    /// once that directory is drained) does the atomic write and its fsync. On
    /// a disk shared with builds one fsync has measured seconds (16 s at host
    /// load 63-83, 2026-12-03), and a settings slider writes on every frame of
    /// its drag, so this work does not belong in the frame.
    ///
    /// Process-wide and keyed by the resolved PATH, not per store: a PLM
    /// session holds two `FileModelStore`s over the same root (its file lane
    /// and the local backend), and each must see the other's pending writes.
    /// Each entry carries the root of the store that queued it (its OWNER):
    /// counts, failures and settling are a store's own, wherever in the file
    /// system its documents are (a Save into `~/Documents` is not under the
    /// root).
    ///
    /// * Latest value wins per path: a write over a pending one replaces it,
    ///   so a burst lands as at most two disk writes (the one in flight, then
    ///   the newest). Writes of one path therefore still land in call order,
    ///   a removal included: a removal queued over a pending write is the
    ///   last word, never undone by the write landing after it.
    /// * An entry stays readable until its write LANDS: the writer copies it
    ///   out with its sequence number and removes it afterwards only if no
    ///   newer value arrived meanwhile. A read never falls through to the old
    ///   file while the new one is being written.
    /// * A state file waits for the documents its store queued before it: a
    ///   Save's document lands before the `@recovery` blob that no longer
    ///   holds the edit, so a crash between them never loses both.
    /// * The lock is never held across file I/O.
    /// * A failed write is reported through
    ///   [`ModelStore::take_persistence_errors`]; a failed DOCUMENT write is
    ///   also named by [`ModelStore::take_failed_writes`] and
    ///   [`ModelStore::write_failed`] (unless a newer write of it is queued,
    ///   which then decides), so its tab is unsaved again. The entry is
    ///   dropped, so reads go back to what is on disk.
    pub(crate) mod write_behind {
        use std::collections::{HashMap, HashSet};
        use std::path::{Path, PathBuf};
        use std::sync::{Arc, Condvar, Mutex, MutexGuard, OnceLock};
        use std::time::{Duration, Instant};

        #[derive(Clone)]
        enum Op {
            Put(Arc<str>),
            Bytes(Arc<[u8]>),
            Remove,
        }

        /// What a queued write is, for counting and for failures.
        #[derive(Clone, Copy, PartialEq, Eq, Debug)]
        pub(crate) enum Kind {
            /// A reserved application file: never a Save the user would
            /// recognise, and read through the lane by everyone.
            State,
            /// A document a Save wrote, under the name it was written as.
            Document,
            /// An export or other file written at a path (no tab to mark).
            Export,
        }

        /// Who queued a write and under which name.
        #[derive(Clone)]
        pub(crate) struct Tag {
            pub(crate) owner: PathBuf,
            pub(crate) kind: Kind,
            pub(crate) name: Arc<str>,
        }

        impl Tag {
            pub(crate) fn new(owner: &Path, kind: Kind, name: &str) -> Self {
                Self { owner: owner.to_path_buf(), kind, name: Arc::from(name) }
            }
        }

        struct Entry {
            op: Op,
            seq: u64,
            /// Copied out by the writer and being written now.
            taken: bool,
            tag: Tag,
        }

        #[derive(Default)]
        struct State {
            pending: HashMap<PathBuf, Entry>,
            next_seq: u64,
            /// Failed writes with the owner each was for: a store drains only
            /// its own failures.
            errors: Vec<(PathBuf, String)>,
            /// Documents whose write failed, by owner and name, not yet taken
            /// by [`take_failed`].
            failed: Vec<(PathBuf, Arc<str>)>,
            /// Documents whose LAST landed write failed ([`write_failed`]);
            /// cleared when a later write of the name lands.
            failed_names: HashSet<(PathBuf, Arc<str>)>,
            /// Directories with a writer thread running. Each directory has
            /// its own writer, so one app's fsyncs never queue behind another
            /// store's (a test binary or an MCP host runs many apps in one
            /// process); a file always maps to the same directory, so the
            /// writes to it keep their order. A writer exits once its
            /// directory has nothing left.
            writers: HashSet<PathBuf>,
            /// The last text read from each reserved file, with the size and
            /// modification time it had: a frame that reads `@recent_documents`
            /// or `@pinned` pays one stat, not an open and a read. Dropped for
            /// a path when the lane writes it.
            read_cache: HashMap<PathBuf, (u64, std::time::SystemTime, String)>,
        }

        struct Lane {
            state: Mutex<State>,
            /// Signalled on new work and on every landed write.
            changed: Condvar,
        }

        fn lane() -> &'static Lane {
            static LANE: OnceLock<Lane> = OnceLock::new();
            LANE.get_or_init(|| Lane { state: Mutex::new(State::default()), changed: Condvar::new() })
        }

        fn lock() -> MutexGuard<'static, State> {
            lane().state.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
        }

        /// How long the write of `path` waits before it starts:
        /// `BREP_STORE_WRITE_DELAY_MS` (read once; a test sets its own per
        /// folder). A test and gate hook that stands in for a slow disk: with
        /// it, every reader that goes to the disk instead of the lane reads
        /// the old file for the whole delay, where on a fast disk it would
        /// pass by luck.
        fn landing_delay(path: &Path) -> Duration {
            static FROM_ENV: OnceLock<u64> = OnceLock::new();
            let ms = *FROM_ENV.get_or_init(|| {
                std::env::var("BREP_STORE_WRITE_DELAY_MS").ok().and_then(|v| v.trim().parse().ok()).unwrap_or(0)
            });
            #[cfg(not(test))]
            let _ = path;
            Duration::from_millis(ms)
        }








        fn enqueue(path: PathBuf, op: Op, tag: Tag) {
            let mut state = lock();
            state.next_seq += 1;
            let seq = state.next_seq;
            let dir = directory(&path);
            state.pending.insert(path, Entry { op, seq, taken: false, tag });
            if !state.writers.contains(&dir) {
                let for_writer = dir.clone();
                let spawned =
                    std::thread::Builder::new().name("brep-store-writer".into()).spawn(move || writer(for_writer));
                match spawned {
                    Ok(_) => {
                        state.writers.insert(dir);
                    }
                    Err(e) => {
                        // No thread: write here, as the store always did.
                        drop(state);
                        log::warn!("store writer thread did not start ({e}); writing on the caller");
                        while matches!(write_one(&dir), Step::Wrote) {}
                        return;
                    }
                }
            }
            drop(state);
            lane().changed.notify_all();
        }

        /// Queue `contents` for `path`.
        pub(crate) fn put(path: PathBuf, contents: &str, tag: Tag) {
            enqueue(path, Op::Put(Arc::from(contents)), tag);
        }

        /// Queue `contents` (bytes) for `path`.
        pub(crate) fn put_bytes(path: PathBuf, contents: &[u8], tag: Tag) {
            enqueue(path, Op::Bytes(Arc::from(contents)), tag);
        }

        /// Queue the removal of `path` (a missing file is not an error).
        pub(crate) fn remove(path: PathBuf, tag: Tag) {
            enqueue(path, Op::Remove, tag);
        }

        /// What a pending write says `path` holds: `Some(Some(text))` for a
        /// pending write, `Some(None)` for a pending removal, `None` when
        /// nothing is pending and the disk is the answer.
        pub(crate) fn pending(path: &Path) -> Option<Option<String>> {
            lock().pending.get(path).map(|entry| match &entry.op {
                Op::Put(text) => Some(text.to_string()),
                Op::Bytes(bytes) => Some(String::from_utf8_lossy(bytes).into_owned()),
                Op::Remove => None,
            })
        }

        /// [`pending`], as bytes.
        pub(crate) fn pending_bytes(path: &Path) -> Option<Option<Vec<u8>>> {
            lock().pending.get(path).map(|entry| match &entry.op {
                Op::Put(text) => Some(text.as_bytes().to_vec()),
                Op::Bytes(bytes) => Some(bytes.to_vec()),
                Op::Remove => None,
            })
        }

        /// The files directly in `dir` with a pending write: each path with
        /// its size when it is a write, `None` when it is a removal. What a
        /// folder listing merges over what the disk shows. Take this snapshot
        /// BEFORE reading the directory or its cache. A write finishing during
        /// that read is then in the snapshot, on disk, or both. The overlay
        /// resolves each path once, with pending changes taking precedence.
        pub(crate) fn pending_in(dir: &Path) -> Vec<(PathBuf, Option<u64>)> {
            lock()
                .pending
                .iter()
                .filter(|(path, _)| path.parent() == Some(dir))
                .map(|(path, entry)| {
                    let size = match &entry.op {
                        Op::Put(text) => Some(text.len() as u64),
                        Op::Bytes(bytes) => Some(bytes.len() as u64),
                        Op::Remove => None,
                    };
                    (path.clone(), size)
                })
                .collect()
        }

        /// What `path` holds: a pending write's value, else the file (served
        /// from the read cache while its size and modification time match).
        /// For the small reserved files: a document is read with [`pending`]
        /// and then the disk, never cached here.
        pub(crate) fn read(path: &Path) -> Option<String> {
            if let Some(pending) = pending(path) {
                return pending;
            }
            let Ok(meta) = std::fs::metadata(path) else {
                lock().read_cache.remove(path);
                return None;
            };
            let stamp = meta.modified().ok().map(|modified| (meta.len(), modified));
            if let Some((len, modified)) = stamp {
                if let Some((cached_len, cached_modified, text)) = lock().read_cache.get(path) {
                    if *cached_len == len && *cached_modified == modified {
                        return Some(text.clone());
                    }
                }
            }
            let text = std::fs::read_to_string(path).ok()?;
            if let Some((len, modified)) = stamp {
                let mut state = lock();
                // A write queued meanwhile is newer than what was just read.
                if !state.pending.contains_key(path) {
                    state.read_cache.insert(path.to_path_buf(), (len, modified, text.clone()));
                }
            }
            Some(text)
        }

        /// Whether `path` has a pending write (not a removal).
        pub(crate) fn pending_put(path: &Path) -> Option<bool> {
            lock().pending.get(path).map(|entry| !matches!(entry.op, Op::Remove))
        }

        /// Writes still pending that `owner` queued, of the kinds `counted`
        /// admits (with each entry's name and path): a store counts its own,
        /// never another store's (the lane is process-wide).
        pub(crate) fn count_where(owner: &Path, counted: impl Fn(Kind, &str, &Path) -> bool) -> usize {
            lock()
                .pending
                .iter()
                .filter(|(path, entry)| entry.tag.owner == owner && counted(entry.tag.kind, &entry.tag.name, path))
                .count()
        }

        /// Every write still pending that `owner` queued.
        pub(crate) fn count(owner: &Path) -> usize {
            count_where(owner, |_, _, _| true)
        }

        /// Failed writes `owner` queued, since the last drain, oldest first.
        pub(crate) fn take_errors(owner: &Path) -> Vec<String> {
            let mut state = lock();
            let (mine, others) = std::mem::take(&mut state.errors).into_iter().partition(|(of, _)| of == owner);
            state.errors = others;
            mine.into_iter().map(|(_, error)| error).collect()
        }

        /// The documents `owner` wrote whose write failed after it was
        /// queued, by the name they were written as, each once.
        pub(crate) fn take_failed(owner: &Path) -> Vec<String> {
            let mut state = lock();
            let (mine, others) = std::mem::take(&mut state.failed).into_iter().partition(|(of, _)| of == owner);
            state.failed = others;
            mine.into_iter().map(|(_, name)| name.to_string()).collect()
        }

        /// Whether the last landed write of document `name` that `owner`
        /// queued failed.
        pub(crate) fn write_failed(owner: &Path, name: &str) -> bool {
            lock().failed_names.contains(&(owner.to_path_buf(), Arc::from(name)))
        }

        /// Block until every write queued before this call has landed (or
        /// was replaced by a newer one) or `limit` passed; `true` when they
        /// have. Writes queued meanwhile are not waited for, so a test binary's
        /// other tests writing all along cannot starve it. For process exit
        /// and tests — never the frame.
        pub(crate) fn flush(limit: Duration) -> bool {
            wait_landed(limit, |_, _| true)
        }

        /// [`flush`], for the write of `path` only: what a reader of that one
        /// file behind the store (a streamed download) waits for. `true` once
        /// nothing is pending for it.
        pub(crate) fn landed(path: &Path, limit: Duration) -> bool {
            wait_landed(limit, |pending, _| pending == path)
        }

        /// [`flush`], for the documents and exports `owner` queued only: what
        /// a caller that reads the disk behind the store (the MCP `files`
        /// command) waits for first.
        pub(crate) fn settle(owner: &Path, limit: Duration) -> bool {
            wait_landed(limit, |_, tag| &tag.owner == owner && tag.kind != Kind::State)
        }

        fn wait_landed(limit: Duration, of: impl Fn(&Path, &Tag) -> bool) -> bool {
            let deadline = Instant::now() + limit;
            let mut state = lock();
            let upto = state.next_seq;
            while state.pending.iter().any(|(path, entry)| entry.seq <= upto && of(path, &entry.tag)) {
                let now = Instant::now();
                if now >= deadline {
                    // Exit and tests only: name what did not land, and
                    // whether its write is in flight (a stalled fsync) or
                    // still queued.
                    for (path, entry) in state.pending.iter().filter(|(path, entry)| entry.seq <= upto && of(path, &entry.tag)) {
                        let at = if entry.taken { "being written" } else { "queued" };
                        eprintln!("write-behind: {} not landed after {limit:?} ({at})", path.display());
                    }
                    return false;
                }
                state = match lane().changed.wait_timeout(state, deadline - now) {
                    Ok((state, _)) => state,
                    Err(poisoned) => poisoned.into_inner().0,
                };
            }
            true
        }

        /// The directory whose writer lands `path`.
        fn directory(path: &Path) -> PathBuf {
            path.parent().map(Path::to_path_buf).unwrap_or_default()
        }

        enum Step {
            /// A write landed (or failed).
            Wrote,
            /// The directory has writes, all held behind documents not yet
            /// landed (see the module's ordering rule).
            Held,
            /// Nothing left for the directory.
            Idle,
        }

        /// Land `dir`'s writes, oldest first, then exit. The exit is decided
        /// under the lock an enqueue takes, so a write queued for `dir` either
        /// is seen here or starts a new writer.
        fn writer(dir: PathBuf) {
            loop {
                match write_one(&dir) {
                    Step::Wrote => {}
                    Step::Held => {
                        // Woken by the document landing (every landed write
                        // signals); the timeout is a backstop, not the rule.
                        let state = lock();
                        let _ = lane().changed.wait_timeout(state, Duration::from_millis(200));
                    }
                    Step::Idle => {
                        let mut state = lock();
                        let more = state.pending.iter().any(|(path, entry)| !entry.taken && directory(path) == dir);
                        if !more {
                            state.writers.remove(&dir);
                            return;
                        }
                    }
                }
            }
        }

        /// Whether a state file's write must wait: its owner queued a
        /// document or export before it that has not landed.
        fn held(state: &State, entry: &Entry) -> bool {
            entry.tag.kind == Kind::State
                && state.pending.values().any(|other| {
                    other.tag.kind != Kind::State && other.tag.owner == entry.tag.owner && other.seq < entry.seq
                })
        }

        /// Write `dir`'s oldest untaken entry that is not held.
        fn write_one(dir: &Path) -> Step {
            let job = {
                let mut state = lock();
                let mut waiting = false;
                let mut next: Option<(PathBuf, u64)> = None;
                for (path, entry) in state.pending.iter().filter(|(path, entry)| !entry.taken && directory(path) == dir) {
                    if held(&state, entry) {
                        waiting = true;
                    } else if next.as_ref().is_none_or(|(_, seq)| entry.seq < *seq) {
                        next = Some((path.clone(), entry.seq));
                    }
                }
                let Some((path, _)) = next else {
                    return if waiting { Step::Held } else { Step::Idle };
                };
                let entry = state.pending.get_mut(&path).expect("chosen under the lock");
                entry.taken = true;
                (path, entry.op.clone(), entry.seq, entry.tag.clone())
            };
            let (path, op, seq, tag) = job;
            let delay = landing_delay(&path);
            if !delay.is_zero() {
                std::thread::sleep(delay);
            }
            let write = |bytes: &[u8]| {
                let parent = path.parent().filter(|parent| !parent.as_os_str().is_empty());
                parent
                    .map_or(Ok(()), std::fs::create_dir_all)
                    .and_then(|()| super::super::write_atomic(&path, bytes, false))
                    .map_err(|e| format!("write {}: {e}", path.display()))
            };
            let result = match &op {
                Op::Put(text) => write(text.as_bytes()),
                Op::Bytes(bytes) => write(bytes),
                Op::Remove => match std::fs::remove_file(&path) {
                    Err(e) if e.kind() != std::io::ErrorKind::NotFound => {
                        Err(format!("remove {}: {e}", path.display()))
                    }
                    _ => Ok(()),
                },
            };
            {
                let mut state = lock();
                // Superseded: a newer write of this path is queued, and it,
                // not this one, says what the file holds.
                let current = state.pending.get(&path).is_some_and(|entry| entry.seq == seq);
                if current {
                    state.pending.remove(&path);
                }
                state.read_cache.remove(&path);
                let key = (tag.owner.clone(), tag.name.clone());
                match result {
                    Err(error) => {
                        log::warn!("{error}");
                        state.errors.push((tag.owner.clone(), error));
                        if tag.kind == Kind::Document && current {
                            state.failed.push(key.clone());
                            state.failed_names.insert(key);
                        }
                    }
                    Ok(()) if tag.kind == Kind::Document => {
                        state.failed_names.remove(&key);
                    }
                    Ok(()) => {}
                }
            }
            lane().changed.notify_all();
            // The frame loop shows a "Saving" activity while writes are
            // pending; ask for the frame that clears it (and drains a failure).
            crate::plm::native::request_wake();
            Step::Wrote
        }
    }

    pub struct FileModelStore {
        app_dir: PathBuf,
        dir: PathBuf,
        browser_dir: RefCell<PathBuf>,
        /// See [`ModelStore::mutation_generation`]. A plain `Cell` — this store
        /// is built once and held behind one `Box`, never cloned.
        mutations: Cell<u64>,
        /// Said once, on the first frame: why a session that asked for a PLM is
        /// on the file stores instead. Empty in every file-only session.
        notices: RefCell<Vec<String>>,
        /// The PLM configured in `app_dir` (read once, when the store is
        /// built) and why this session is not on it: the PLM tab's status.
        plm: RefCell<Option<crate::plm::connection::Session>>,
        /// Where `plm`'s URL came from: `plm.json`, unless the launch named
        /// it by switch or variable ([`Self::with_plm_launch`]).
        plm_source: Cell<crate::plm::config::Source>,
        /// The explorer's last listing (see [`Listing`]).
        listing: RefCell<Option<Listing>>,
        /// The models folder's document names [`ModelStore::list`] last read.
        names: RefCell<Option<Names>>,
        /// Documents are written on the caller, not behind ([`Self::in_line`]).
        in_line: bool,
    }

    /// The document names `list` read, and what they were taken under. The
    /// File state blob asks for them on every frame; without this each frame
    /// did a `read_dir`. A name list changes only when a file is created,
    /// deleted or renamed, which moves the folder's own modification time,
    /// so it is reused while that time and this store's mutation generation
    /// match, never when taken within [`RACY_WINDOW`] of that time, and for at
    /// most [`LISTING_TTL`].
    struct Names {
        dir_modified: Option<std::time::SystemTime>,
        generation: u64,
        taken: std::time::Instant,
        racy: bool,
        names: Vec<String>,
    }

    /// One directory listing the explorer drew, and what it was taken under.
    /// The explorer asks for its folder on every frame it is open; without
    /// this each frame did a `read_dir` and three stats per entry. Reused
    /// while the folder, the extensions, the folder's own modification time
    /// (a file created, deleted or renamed in it) and this store's mutation
    /// generation all match, and for at most [`LISTING_TTL`] — a file
    /// rewritten in place by another program changes no folder time, so its
    /// size and date are re-read within that.
    struct Listing {
        dir: PathBuf,
        extensions: Vec<String>,
        dir_modified: Option<std::time::SystemTime>,
        generation: u64,
        taken: std::time::Instant,
        /// Taken within [`RACY_WINDOW`] of the folder's modification time (or
        /// with none known): a change in the same clock tick would leave that
        /// time unmoved, so the listing is never reused (git's racy-clean rule).
        racy: bool,
        entries: Vec<BrowserEntry>,
    }

    const LISTING_TTL: std::time::Duration = std::time::Duration::from_secs(1);
    /// File times come from a coarse clock (a few ms on Linux).
    const RACY_WINDOW: std::time::Duration = std::time::Duration::from_millis(100);

    impl FileModelStore {
        pub fn new() -> Self {
            // The one config-directory rule, shared with the PLM's two files.
            let app_dir = crate::plm::config::app_config_dir();
            let plm = configured_plm(&app_dir);
            Self {
                dir: app_dir.join("models"),
                browser_dir: RefCell::new(app_dir.join("models")),
                app_dir,
                mutations: Cell::new(0),
                notices: RefCell::new(Vec::new()),
                plm: RefCell::new(plm),
                plm_source: Cell::new(crate::plm::config::Source::File),
                listing: RefCell::new(None),
                names: RefCell::new(None),
                in_line: false,
            }
        }

        /// A store rooted at an explicit directory — used by the round-trip test.
        /// The tests stay headless and exercise the same egui explorer path.
        ///
        /// COLLAPSES the two directories [`Self::new`] keeps apart: models and
        /// reserved state land together. That is what a unit test wants and
        /// what a session must not have — see [`Self::rooted_at`].
        #[cfg_attr(not(test), allow(dead_code))]
        pub fn with_dir(dir: PathBuf) -> Self {
            Self {
                app_dir: dir.clone(),
                browser_dir: RefCell::new(dir.clone()),
                dir,
                mutations: Cell::new(0),
                notices: RefCell::new(Vec::new()),
                plm: RefCell::new(None),
                plm_source: Cell::new(crate::plm::config::Source::File),
                listing: RefCell::new(None),
                names: RefCell::new(None),
                in_line: false,
            }
        }

        /// A store rooted at `root` with the SAME split [`Self::new`] makes
        /// under the user's config directory: models in `<root>/models`,
        /// reserved application state in `<root>`. The models directory is
        /// created now, so the explorer opens on a real location rather than on
        /// a path that does not exist yet.
        pub fn rooted_at(root: PathBuf) -> Self {
            let models = root.join("models");
            let _ = std::fs::create_dir_all(&models);
            let plm = configured_plm(&root);
            Self {
                app_dir: root,
                browser_dir: RefCell::new(models.clone()),
                dir: models,
                mutations: Cell::new(0),
                notices: RefCell::new(Vec::new()),
                plm: RefCell::new(plm),
                plm_source: Cell::new(crate::plm::config::Source::File),
                listing: RefCell::new(None),
                names: RefCell::new(None),
                in_line: false,
            }
        }

        /// Write documents on the caller, as before the lane took them: the
        /// PLM session's LOCAL backend, whose mirror counts a write settled
        /// the moment `put` answers and has no way to hear of a late failure.
        /// The reserved files still go behind.
        pub fn in_line(mut self) -> Self {
            self.in_line = true;
            self
        }

        /// The tag of a write this store queues.
        fn tag(&self, kind: write_behind::Kind, name: &str) -> write_behind::Tag {
            write_behind::Tag::new(&self.app_dir, kind, name)
        }

        /// Queue `contents` for `path` as document `name` (written behind), or
        /// write it now ([`Self::in_line`]).
        fn write_document(&self, name: &str, path: PathBuf, contents: &str) -> Result<(), String> {
            if self.in_line {
                return super::write_atomic(&path, contents.as_bytes(), false).map_err(|e| format!("write {}: {e}", path.display()));
            }
            write_behind::put(path, contents, self.tag(write_behind::Kind::Document, name));
            Ok(())
        }

        /// Queue `contents` for `path`, a file with no tab (an export).
        fn write_file(&self, path: PathBuf, contents: &[u8]) -> Result<(), String> {
            if self.in_line {
                return super::write_atomic(&path, contents, false).map_err(|e| format!("write {}: {e}", path.display()));
            }
            let name = path.to_string_lossy().into_owned();
            write_behind::put_bytes(path, contents, self.tag(write_behind::Kind::Export, &name));
            Ok(())
        }

        /// The document names in the models folder on disk (see [`Names`]).
        fn disk_names(&self) -> Vec<String> {
            let dir_modified = std::fs::metadata(&self.dir).and_then(|meta| meta.modified()).ok();
            let generation = self.mutations.get();
            if let Some(cached) = self.names.borrow().as_ref() {
                if !cached.racy
                    && cached.dir_modified == dir_modified
                    && cached.generation == generation
                    && cached.taken.elapsed() < LISTING_TTL
                {
                    return cached.names.clone();
                }
            }
            let mut names: Vec<String> = std::fs::read_dir(&self.dir)
                .into_iter()
                .flatten()
                .flatten()
                .filter_map(|entry| {
                    let name = entry.file_name().to_string_lossy().into_owned();
                    crate::document_class::DocumentClass::of_name(&name)
                        .is_some()
                        .then(|| model_display_name(&name))
                })
                .collect();
            names.sort();
            *self.names.borrow_mut() = Some(Names {
                racy: dir_modified.is_none_or(|modified| {
                    std::time::SystemTime::now().duration_since(modified).map_or(true, |age| age < RACY_WINDOW)
                }),
                dir_modified,
                generation,
                taken: std::time::Instant::now(),
                names: names.clone(),
            });
            names
        }

        /// Queue `notice` for the first frame's notice drain (see
        /// [`ModelStore::take_persistence_errors`]).
        pub fn with_notice(self, notice: String) -> Self {
            self.notices.borrow_mut().push(notice);
            self
        }

        /// The PLM this launch resolved — `url` from `source`, which may be
        /// `--plm-url` or `BREP_PLM_URL` rather than this root's `plm.json` —
        /// as the session the PLM tab shows (not connected, reason unknown).
        pub fn with_plm_launch(self, url: String, source: crate::plm::config::Source) -> Self {
            use crate::plm::connection::{Keep, Session, Status};
            *self.plm.borrow_mut() = Some(Session { status: Status::NotConnected { url, reason: None }, keep: Keep::Files(self.app_dir.clone()) });
            self.plm_source.set(source);
            self
        }

        /// Keep why this session is not on its configured PLM, for the PLM
        /// tab (the notice above is drained on the first frame).
        pub fn with_plm_reason(self, reason: String) -> Self {
            if let Some(session) = self.plm.borrow_mut().as_mut() {
                if let crate::plm::connection::Status::NotConnected { url, reason: kept } = &mut session.status {
                    // The boot's sentence names the server first; the tab
                    // already does.
                    let own = format!("PLM at {url}: ");
                    *kept = Some(reason.strip_prefix(&own).map(str::to_string).unwrap_or(reason));
                }
            }
            self
        }

        /// The root D5's files live in.
        pub(crate) fn root(&self) -> &std::path::Path {
            &self.app_dir
        }

        /// Record that a write or a delete LANDED (see
        /// [`ModelStore::mutation_generation`]).
        fn bump(&self) {
            self.mutations.set(self.mutations.get().wrapping_add(1));
        }

        /// Resolve a name to a path. Explicit paths remain supported for existing
        /// callers; a bare name maps to `<dir>/<sanitized>.nbrep`.
        fn resolve(&self, name: &str) -> PathBuf {
            Self::resolve_in(&self.app_dir, &self.dir, name)
        }

        fn resolve_in(app_dir: &Path, dir: &Path, name: &str) -> PathBuf {
            if let Some(path) = Self::reserved_path(app_dir, name) {
                return path;
            }
            Self::document_path(dir, name)
        }

        /// The file a RESERVED application name (`@settings`, `@dock_layout`,
        /// `@recovery`, ...) lives in, or `None` for a document name. These
        /// are the writes that go through the write-behind lane
        /// ([`write_behind`]): the UI's own state, never a user's Save.
        fn reserved_path(app_dir: &Path, name: &str) -> Option<PathBuf> {
            let file = match name {
                SETTINGS_KEY => "settings.json",
                FEATURE_PALETTE_DISPLAY_KEY => "feature_palette_display.json",
                DOCK_LAYOUT_KEY => "dock_layout.json",
                PINNED_KEY => "pinned.json",
                RECOVERY_KEY => "recovery.json",
                KICAD_LIBRARY_KEY => "kicad_library.json",
                super::PART_LIBRARY_KEY => "part_library.json",
                crate::panels::cam_library::CAM_TOOL_LIBRARY_KEY => "cam_tools.json",
                super::RECENT_DOCUMENTS_KEY => "recent_documents.json",
                super::RECENT_THUMBNAILS_KEY => "recent_thumbnails.json",
                super::RECENT_LABELS_KEY => "recent_labels.json",
                PLM_IMPORT_KEY => "plm_import.json",
                super::PLUGINS_KEY => "plugins.json",
                super::JAVASCRIPT_DRAFT_KEY => "javascript_draft.js",
                _ => return None,
            };
            Some(app_dir.join(file))
        }

        fn document_path(dir: &Path, name: &str) -> PathBuf {
            if name.contains('/') || name.contains('\\') {
                return PathBuf::from(name);
            }
            let class = crate::document_class::DocumentClass::of_name(name).unwrap_or_default();
            let safe: String = crate::document_class::strip_class_extension(name)
                .chars()
                .map(|c| {
                    if c.is_ascii_alphanumeric() || c == '-' || c == '_' || c == '.' {
                        c
                    } else {
                        '_'
                    }
                })
                .collect();
            dir.join(class.file_name(&safe))
        }

        fn home_dir() -> PathBuf {
            if let Some(root) = crate::files_root::root() {
                return root.to_path_buf();
            }
            std::env::var_os("HOME")
                .map(PathBuf::from)
                .or_else(|| std::env::current_dir().ok())
                .unwrap_or_else(|| PathBuf::from("."))
        }

        /// `entries` (a listing of `dir` from the disk) with the writes still
        /// on their way over it: a file being saved or exported is listed (at
        /// its new size), one being removed is not.
        fn with_pending(
            pending: Vec<(PathBuf, Option<u64>)>,
            extensions: &[&str],
            mut entries: Vec<BrowserEntry>,
        ) -> Vec<BrowserEntry> {
            if pending.is_empty() {
                return entries;
            }
            // A file being written is as new as the write.
            let now = std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .ok()
                .map(|d| d.as_secs_f64());
            for (path, size) in pending {
                let identity = path.to_string_lossy().into_owned();
                let at = entries.iter().position(|entry| entry.identity == identity);
                match (size, at) {
                    (None, Some(at)) => {
                        entries.remove(at);
                    }
                    (Some(size), Some(at)) => {
                        entries[at].size = Some(size);
                        entries[at].modified = now;
                    }
                    (Some(size), None) if Self::matches_extension(&path, extensions) => {
                        let modified = now;
                        entries.push(BrowserEntry {
                            name: path.file_name().unwrap_or_default().to_string_lossy().into_owned(),
                            identity,
                            is_dir: false,
                            size: Some(size),
                            modified,
                        });
                    }
                    _ => {}
                }
            }
            entries.sort_by(|a, b| {
                b.is_dir
                    .cmp(&a.is_dir)
                    .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
            });
            entries
        }

        fn matches_extension(path: &Path, extensions: &[&str]) -> bool {
            extensions.is_empty()
                || extensions.iter().any(|extension| {
                    let wanted = extension.trim_start_matches('.').to_ascii_lowercase();
                    let name = path
                        .file_name()
                        .unwrap_or_default()
                        .to_string_lossy()
                        .to_ascii_lowercase();
                    name.ends_with(&format!(".{wanted}"))
                })
        }
    }

    impl ModelStore for FileModelStore {
        fn local_state_dir(&self) -> Option<std::path::PathBuf> {
            Some(self.app_dir.clone())
        }

        #[cfg(feature = "automation")]
        fn files(&self, request: &brep_mcp_core::files::Request) -> Result<brep_mcp_core::files::Reply, String> {
            // These operations read and change the folders on disk, behind
            // the store: this store's Saves and exports land first.
            if !write_behind::settle(&self.app_dir, std::time::Duration::from_secs(600)) {
                return Err("this session's saves did not reach the disk within 600 s".into());
            }
            std::fs::create_dir_all(&self.dir).map_err(|e| e.to_string())?;
            let backend = brep_mcp_core::files::native::NativeFiles::new([
                ("documents".into(), self.dir.clone()), ("workspace".into(), self.dir.clone()),
            ])?;
            let reply = brep_mcp_core::files::execute(&backend, request)?;
            if !request.operation.annotations().read_only { self.mutations.set(self.mutations.get().wrapping_add(1)); }
            Ok(reply)
        }

        fn backend_label(&self) -> String {
            format!("filesystem: {}", self.dir.display())
        }

        fn local_files(&self) -> Option<&dyn ModelStore> {
            Some(self)
        }

        // A Save's cheap refusals (outside the files root, write-protected)
        // are its `Err`; the write itself lands behind, as do the reserved
        // application files and exports, and their failures arrive here after
        // `write` returned; so does the boot notice.
        fn take_persistence_errors(&self) -> Vec<String> {
            let mut errors = std::mem::take(&mut *self.notices.borrow_mut());
            errors.extend(write_behind::take_errors(&self.app_dir));
            errors
        }

        fn take_failed_writes(&self) -> Vec<String> {
            write_behind::take_failed(&self.app_dir)
        }

        fn write_failed(&self, name: &str) -> bool {
            write_behind::write_failed(&self.app_dir, name)
        }

        /// Everything this store queued that has not landed (the close path
        /// waits on this before quitting).
        fn pending_writes(&self) -> usize {
            write_behind::count(&self.app_dir)
        }

        /// Saves and exports on their way to the disk; the application's own
        /// state files are not a save the user would recognise.
        fn pending_saves(&self) -> usize {
            write_behind::count_where(&self.app_dir, |kind, _, _| kind != write_behind::Kind::State)
        }

        /// The Saves and exports on their way, less those of the documents
        /// under `names`. The state files are never counted: everything in
        /// the process reads them through the lane, pending values first.
        fn pending_writes_except(&self, names: &[&str]) -> usize {
            let skipped: Vec<PathBuf> = names.iter().map(|name| self.resolve(name)).collect();
            write_behind::count_where(&self.app_dir, |kind, name, path| {
                kind != write_behind::Kind::State && !names.contains(&name) && !skipped.iter().any(|skip| skip == path)
            })
        }

        fn plm_session(&self) -> Option<crate::plm::connection::Session> {
            self.plm.borrow().clone()
        }

        fn plm_url_setting(&self) -> Option<crate::plm::connection::UrlSetting> {
            use crate::plm::connection::{Status, UrlSetting};
            let plm = self.plm.borrow();
            let url = plm.as_ref().map(|session| match &session.status {
                Status::Connected { url, .. } | Status::NotConnected { url, .. } => url.clone(),
            });
            Some(UrlSetting {
                dir: self.app_dir.clone(),
                url: url.filter(|url| !url.is_empty()),
                source: plm.as_ref().map(|_| self.plm_source.get()),
            })
        }

        fn save_plm_url(&self, url: &str) -> Result<crate::plm::connection::UrlSaved, String> {
            let (url, token_dropped) = crate::plm::config::repoint(&self.app_dir, url)?;
            // A session on plm.json moves to the new server now (signed out:
            // the tab's sign-in reaches it). One a switch or variable named
            // keeps that URL for this launch; plm.json is for the next.
            if self.plm_source.get() == crate::plm::config::Source::File {
                *self.plm.borrow_mut() = configured_plm(&self.app_dir);
            }
            Ok(crate::plm::connection::UrlSaved { url, token_dropped })
        }

        // The folder as the disk has it, with the writes still on their way
        // over it: a document just saved is listed before its file lands, and
        // one just removed is not.
        fn list(&self) -> Vec<String> {
            let pending = write_behind::pending_in(&self.dir);
            let mut names = self.disk_names();
            let mut changed = false;
            for (path, size) in pending {
                let file = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
                if crate::document_class::DocumentClass::of_name(&file).is_none() {
                    continue;
                }
                let name = model_display_name(&file);
                let listed = names.contains(&name);
                if size.is_some() && !listed {
                    names.push(name);
                    changed = true;
                } else if size.is_none() && listed {
                    names.retain(|other| *other != name);
                }
            }
            if changed {
                names.sort();
            }
            names
        }

        fn read(&self, name: &str) -> Option<String> {
            if let Some(path) = Self::reserved_path(&self.app_dir, name) {
                return write_behind::read(&path);
            }
            let path = self.resolve(name);
            if !crate::files_root::allowed(&path) {
                return None;
            }
            // A Save still on its way is what the document holds.
            if let Some(pending) = write_behind::pending(&path) {
                return pending;
            }
            std::fs::read_to_string(path).ok()
        }

        // A stat, not a read: an assembly's Save asks this of every part it places.
        fn residency(&self, name: &str) -> Residency {
            let path = self.resolve(name);
            if !crate::files_root::allowed(&path) {
                return Residency::Absent;
            }
            let present = write_behind::pending_put(&path).unwrap_or_else(|| path.is_file());
            if present { Residency::Resident } else { Residency::Absent }
        }

        fn write(&self, name: &str, contents: &str) -> Result<(), String> {
            // The UI's own state (settings, layout, recovery, recents) is
            // written behind: the frame never waits on its fsync.
            if let Some(path) = Self::reserved_path(&self.app_dir, name) {
                write_behind::put(path, contents, self.tag(write_behind::Kind::State, name));
                self.bump();
                return Ok(());
            }
            let path = self.resolve(name);
            if !crate::files_root::allowed(&path) {
                return Err(format!("{} is outside this session's files", path.display()));
            }
            // A write-protected file stays as it is: the atomic write replaces
            // the file by a rename, which the protection does not stop, so the
            // store asks first (owner 2026-12-02: save what can be saved and
            // say what could not).
            if std::fs::metadata(&path).is_ok_and(|meta| meta.permissions().readonly()) {
                return Err(format!("{} is read-only (write-protected on disk)", path.display()));
            }
            if let Some(parent) = path.parent() {
                std::fs::create_dir_all(parent).map_err(|e| format!("create models dir: {e}"))?;
            }
            // The refusals above answer now; the write and its fsync land
            // behind the frame, and a failure there names this document in
            // `take_failed_writes` (its tab is unsaved again).
            self.write_document(name, path, contents)?;
            self.bump();
            Ok(())
        }

        fn mutation_generation(&self) -> u64 {
            self.mutations.get()
        }

        fn remove(&self, name: &str) -> Result<(), String> {
            if let Some(path) = Self::reserved_path(&self.app_dir, name) {
                // A delete that finds nothing changes nothing (see below).
                if write_behind::pending_put(&path).unwrap_or_else(|| path.is_file()) {
                    write_behind::remove(path, self.tag(write_behind::Kind::State, name));
                    self.bump();
                }
                return Ok(());
            }
            let path = self.resolve(name);
            // A Save of it still on its way: the removal is queued after it,
            // so the write landing later cannot bring the file back.
            if write_behind::pending(&path).is_some() {
                if write_behind::pending_put(&path) == Some(true) || path.is_file() {
                    write_behind::remove(path, self.tag(write_behind::Kind::Document, name));
                    self.bump();
                }
                return Ok(());
            }
            match std::fs::remove_file(path) {
                // A delete that found nothing changed nothing, so it does not
                // count: the generation tracks CONTENT, not calls.
                Ok(()) => {
                    self.bump();
                    Ok(())
                }
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(()),
                Err(e) => Err(format!("remove: {e}")),
            }
        }

        fn canonical_identity(&self, name: &str) -> String {
            // `resolve` is where every read and write goes, so it IS the
            // document a name means; the explorer spells paths the same way.
            self.resolve(name).to_string_lossy().into_owned()
        }

        fn canonicalizer(&self) -> super::Canonicalizer {
            let (app_dir, dir) = (self.app_dir.clone(), self.dir.clone());
            std::rc::Rc::new(move |name| Self::resolve_in(&app_dir, &dir, name).to_string_lossy().into_owned())
        }

        fn browser_location(&self) -> String {
            self.browser_dir.borrow().display().to_string()
        }

        fn browser_entries(&self, extensions: &[&str]) -> Vec<BrowserEntry> {
            let dir = self.browser_dir.borrow().clone();
            let pending = write_behind::pending_in(&dir);
            let dir_modified = std::fs::metadata(&dir).and_then(|meta| meta.modified()).ok();
            let generation = self.mutations.get();
            if let Some(listing) = self.listing.borrow().as_ref() {
                if !listing.racy
                    && listing.dir == dir
                    && listing.extensions.iter().map(String::as_str).eq(extensions.iter().copied())
                    && listing.dir_modified == dir_modified
                    && listing.generation == generation
                    && listing.taken.elapsed() < LISTING_TTL
                {
                    return Self::with_pending(pending, extensions, listing.entries.clone());
                }
            }
            let mut entries: Vec<BrowserEntry> = std::fs::read_dir(&dir)
                .into_iter()
                .flatten()
                .flatten()
                .filter_map(|entry| {
                    let path = entry.path();
                    let is_dir = path.is_dir();
                    if !(is_dir || (path.is_file() && Self::matches_extension(&path, extensions))) {
                        return None;
                    }
                    let meta = entry.metadata().ok();
                    let size = meta.as_ref().filter(|m| m.is_file()).map(|m| m.len());
                    let modified = meta
                        .as_ref()
                        .and_then(|m| m.modified().ok())
                        .and_then(|t| t.duration_since(std::time::UNIX_EPOCH).ok())
                        .map(|d| d.as_secs_f64());
                    Some(BrowserEntry {
                        name: entry.file_name().to_string_lossy().into_owned(),
                        identity: path.to_string_lossy().into_owned(),
                        is_dir,
                        size,
                        modified,
                    })
                })
                .collect();
            entries.sort_by(|a, b| {
                b.is_dir
                    .cmp(&a.is_dir)
                    .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
            });
            *self.listing.borrow_mut() = Some(Listing {
                dir: dir.clone(),
                extensions: extensions.iter().map(|extension| extension.to_string()).collect(),
                racy: dir_modified.is_none_or(|modified| {
                    std::time::SystemTime::now().duration_since(modified).map_or(true, |age| age < RACY_WINDOW)
                }),
                dir_modified,
                generation,
                taken: std::time::Instant::now(),
                entries: entries.clone(),
            });
            Self::with_pending(pending, extensions, entries)
        }

        fn browser_enter(&self, identity: &str) -> Result<(), String> {
            let path = PathBuf::from(identity);
            if !path.is_dir() || !crate::files_root::allowed(&path) {
                return Err(format!("not a directory: {}", path.display()));
            }
            *self.browser_dir.borrow_mut() = path;
            Ok(())
        }

        fn browser_up(&self) -> Result<(), String> {
            let parent = self.browser_dir.borrow().parent().map(Path::to_path_buf);
            // Confined: the root is as high as the browser climbs.
            if let Some(parent) = parent.filter(|parent| crate::files_root::allowed(parent)) {
                *self.browser_dir.borrow_mut() = parent;
            }
            Ok(())
        }

        fn browser_home(&self) -> Result<(), String> {
            *self.browser_dir.borrow_mut() = Self::home_dir();
            Ok(())
        }

        fn browser_root(&self) -> Result<(), String> {
            if let Some(root) = crate::files_root::root() {
                *self.browser_dir.borrow_mut() = root.to_path_buf();
                return Ok(());
            }
            let current = self.browser_dir.borrow().clone();
            let root = current
                .ancestors()
                .last()
                .map(Path::to_path_buf)
                .unwrap_or_else(|| PathBuf::from(std::path::MAIN_SEPARATOR.to_string()));
            *self.browser_dir.borrow_mut() = root;
            Ok(())
        }

        fn browser_navigate(&self, location: &str) -> Result<(), String> {
            // Rebuilt from its components: a typed `C:\models/sub` (or
            // `/models//sub/`) is the folder the walker lists as
            // `C:\models\sub`, and a file written there must carry the same
            // identity, or one file reads as two.
            let path: PathBuf = PathBuf::from(location).components().collect();
            if path.is_dir() && crate::files_root::allowed(&path) {
                *self.browser_dir.borrow_mut() = path;
                Ok(())
            } else {
                Err(format!("not a directory: {location}"))
            }
        }

        fn browser_places(&self) -> Vec<BrowserPlace> {
            let home = Self::home_dir();
            let mut places = vec![BrowserPlace {
                label: "Home".into(),
                location: home.display().to_string(),
                kind: PlaceKind::Home,
            }];
            for (label, sub, kind) in [
                ("Documents", "Documents", PlaceKind::Documents),
                ("Downloads", "Downloads", PlaceKind::Downloads),
            ] {
                let path = home.join(sub);
                if path.is_dir() {
                    places.push(BrowserPlace {
                        label: label.into(),
                        location: path.display().to_string(),
                        kind,
                    });
                }
            }
            places.push(BrowserPlace {
                label: "Models".into(),
                location: self.dir.display().to_string(),
                kind: PlaceKind::Models,
            });
            places.push(BrowserPlace {
                label: "/".into(),
                location: "/".into(),
                kind: PlaceKind::Root,
            });
            // Confined (`--files-root`): only the places inside the root.
            places.retain(|place| crate::files_root::allowed(Path::new(&place.location)));
            places
        }

        fn browser_create_dir(&self, name: &str) -> Result<(), String> {
            let name = PathBuf::from(name);
            if name.components().count() != 1 {
                return Err("folder name must be one path component".into());
            }
            let path = self.browser_dir.borrow().join(name);
            std::fs::create_dir(&path)
                .map_err(|e| format!("create folder {}: {e}", path.display()))
        }

        fn browser_write(&self, name: &str, contents: &str) -> Result<String, String> {
            let file_name = PathBuf::from(name)
                .file_name()
                .ok_or("invalid file name")?
                .to_string_lossy()
                .into_owned();
            let file_name = super::model_file_name(&file_name);
            let path = self.browser_dir.borrow().join(file_name);
            let identity = path.to_string_lossy().into_owned();
            // A Save into the explorer's folder: the document is named by its
            // path, the identity this returns and its tab keeps.
            self.write_document(&identity, path, contents)?;
            // This door writes the file ITSELF rather than going through
            // `write`, so it has to move the generation itself.
            self.bump();
            Ok(identity)
        }

        fn browser_write_bytes(&self, file_name: &str, contents: &[u8]) -> Result<String, String> {
            let file_name = PathBuf::from(file_name)
                .file_name()
                .ok_or("invalid file name")?
                .to_owned();
            let folder = self.browser_dir.borrow().clone();
            // The folder the explorer shows normally exists; the models folder
            // of a fresh store may not yet (the export lane made it too).
            std::fs::create_dir_all(&folder).map_err(|e| format!("create {}: {e}", folder.display()))?;
            let path = folder.join(file_name);
            let identity = path.to_string_lossy().into_owned();
            self.write_file(path, contents)?;
            Ok(identity)
        }

        fn browser_write_new_bytes(&self, file_name: &str, contents: &[u8]) -> Result<String, String> {
            if std::path::Path::new(file_name).file_name().is_none_or(|name| name != file_name) {
                return Err("Enter a single file name".into());
            }
            let folder = self.browser_dir.borrow();
            if !crate::files_root::allowed(&folder) {
                return Err(format!("Export folder {} is outside the file workspace", folder.display()));
            }
            std::fs::create_dir_all(&*folder).map_err(|e| format!("create {}: {e}", folder.display()))?;
            let path = folder.join(file_name);
            // Publish only the fully written file. The exclusive operation also
            // catches a destination that appears after the user chooses a name.
            super::write_atomic_with(&path, contents, false, |temp| {
                #[cfg(any(target_os = "linux", target_os = "macos", windows))]
                return super::rename_exclusive(temp, &path);
                #[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
                {
                    std::fs::hard_link(temp, &path)?;
                    let _ = std::fs::remove_file(temp);
                    Ok(())
                }
            }).map_err(|error| {
                if error.kind() == std::io::ErrorKind::AlreadyExists || std::fs::symlink_metadata(&path).is_ok() {
                    format!("Export destination {} already exists", path.display())
                } else {
                    format!("Publish export {}: {error}", path.display())
                }
            })?;
            self.bump();
            Ok(path.to_string_lossy().into_owned())
        }

        fn browser_write_kicad_project(
            &self,
            name: &str,
            files: &std::collections::BTreeMap<String, String>,
        ) -> Result<String, String> {
            let output = crate::panels::kicad_export::local::directory(&self.browser_dir.borrow(), name, files)?;
            self.bump();
            Ok(output)
        }

        fn browser_write_kicad_archive(&self, name: &str, bytes: &[u8]) -> Result<String, String> {
            let output = crate::panels::kicad_export::local::zip(&self.browser_dir.borrow(), name, bytes)?;
            self.bump();
            Ok(output)
        }

        fn list_external_files(&self, extensions: &[&str]) -> Vec<String> {
            let pending = write_behind::pending_in(&self.dir);
            let wanted: Vec<String> = extensions
                .iter()
                .map(|extension| extension.trim_start_matches('.').to_ascii_lowercase())
                .collect();
            let mut names: Vec<String> = std::fs::read_dir(&self.dir)
                .into_iter()
                .flatten()
                .flatten()
                .filter_map(|entry| {
                    let path = entry.path();
                    path.is_file().then_some(path)
                })
                .filter_map(|path| {
                    let extension = path.extension()?.to_string_lossy().to_ascii_lowercase();
                    wanted.contains(&extension).then(|| {
                        path.file_name()
                            .unwrap_or_default()
                            .to_string_lossy()
                            .into_owned()
                    })
                })
                .collect();
            // An export still on its way is listed; a file being removed is not.
            for (path, size) in pending {
                let name = path.file_name().unwrap_or_default().to_string_lossy().into_owned();
                let extension = path.extension().map(|e| e.to_string_lossy().to_ascii_lowercase());
                if size.is_none() {
                    names.retain(|listed| *listed != name);
                } else if extension.is_some_and(|e| wanted.contains(&e)) && !names.contains(&name) {
                    names.push(name);
                }
            }
            names.sort();
            names
        }

        fn read_external_file(&self, name: &str) -> Option<Vec<u8>> {
            self.read_optional_external_file(name).ok().flatten()
        }

        fn read_optional_external_file(&self, name: &str) -> Result<Option<Vec<u8>>, String> {
            let path = PathBuf::from(name);
            let path = if path.is_absolute() || path.components().count() > 1 {
                path
            } else {
                self.browser_dir.borrow().join(path)
            };
            if !crate::files_root::allowed(&path) {
                return Err(format!("'{name}' is outside the allowed files root"));
            }
            if let Some(pending) = write_behind::pending_bytes(&path) {
                return Ok(pending);
            }
            match std::fs::read(&path) {
                Ok(bytes) => Ok(Some(bytes)),
                Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(None),
                Err(error) => Err(format!("cannot read '{name}': {error}")),
            }
        }

        fn export_file_named(&self, file_name: &str, contents: &str) -> Result<(), String> {
            self.export_file_named_bytes(file_name, contents.as_bytes())
        }

        fn export_file_named_bytes(&self, file_name: &str, contents: &[u8]) -> Result<(), String> {
            std::fs::create_dir_all(&self.dir)
                .map_err(|e| format!("create models dir: {e}"))?;
            let name = PathBuf::from(file_name)
                .file_name()
                .ok_or("invalid export file name")?
                .to_owned();
            let path = self.dir.join(name);
            self.write_file(path, contents)
        }
    }
}

// --- The mirrored store: a synchronous facade over an ASYNC backend ------------
//
// The browser has no synchronous storage big enough for this application. The
// measured numbers that forced this module into existence: one imported STEP
// part serialises to a ~35 MB native BREP payload, and an imported assembly
// document runs 1.0x-12.8x its source STEP text — against `localStorage`'s
// ~5-10 MB per-origin quota. Every backend with room (IndexedDB today, a remote
// server tomorrow) is ASYNC, while [`ModelStore`] is synchronous and the egui
// frame loop that calls it is immediate-mode.
//
// The reconciliation is this module: an in-memory `BTreeMap` MIRROR of the whole
// key space, hydrated from the backend inside the already-async wasm entry
// point (`lib.rs::start`) BEFORE the app is constructed. Because hydration
// completes before the first `read` can happen, a synchronous read never has a
// "not loaded yet" state to represent, and none of the ~55 call sites change.
// Writes mutate the mirror synchronously (so the very next `read` sees them) and
// are pushed to the backend WRITE-BEHIND; a push that fails afterwards surfaces
// through [`ModelStore::take_persistence_errors`].
//
// Hydration is the only WHOLE-key-space read, not the only read. It cannot be:
// the backend is shared with every other tab of the origin, and a mirror that
// only ever loaded at boot goes stale the moment someone else saves — which is
// what made a part saved in one tab un-insertable in another until the user hit
// reload. [`MirrorStore::refresh_key`] re-reads ONE key through
// [`StoreBackend::get`] and folds it in, so the correction costs a single record
// rather than the corpus; what drives it is platform business, and lives in
// [`web_model`](super::web_model).
pub(crate) mod mirror_store {
    use super::{
        model_display_name, BrowserEntry, BrowserPlace, KeySpace, ModelStore, PlaceKind,
        Residency, DOCK_LAYOUT_KEY, FEATURE_PALETTE_DISPLAY_KEY, KICAD_LIBRARY_KEY, PINNED_KEY,
        PLM_IMPORT_KEY, RECOVERY_KEY, SETTINGS_KEY,
    };
    use std::cell::{Cell, RefCell};
    use std::collections::{BTreeMap, BTreeSet, VecDeque};
    use std::future::Future;
    use std::pin::Pin;
    use std::rc::Rc;

    /// The persisted key scheme, VERBATIM from the `localStorage` era so an
    /// existing origin's keys keep their meaning under any backend: model
    /// documents live at `brep-app:model:<relative name>`, explorer folders at
    /// `brep-app:dir:<relative path>/`, and the three reserved application blobs
    /// at `brep-app:settings` / `:dock_layout` / `:pinned` (see [`MirrorStore::key`]).
    pub(crate) const PREFIX: &str = "brep-app:model:";
    pub(crate) const DIR_PREFIX: &str = "brep-app:dir:";
    /// Ordinary binary/text files stay separate from model documents.
    pub(crate) const FILE_PREFIX: &str = "brep-app:file:";

    #[cfg(feature = "automation")]
    mod files { include!("store_files.rs"); }


    /// How many distinct persistence failures the error log keeps before the
    /// oldest is dropped. The log is a user-facing notice channel, not telemetry.
    const MAX_ERRORS: usize = 64;

    /// The future a [`StoreBackend`] hands back. Boxed (not `async fn` in the
    /// trait) because the store is used as `dyn StoreBackend`, and deliberately
    /// NOT `Send`: every host is single-threaded (the browser main thread; the
    /// native test executor below).
    pub(crate) type BackendFuture<T> = Pin<Box<dyn Future<Output = Result<T, String>>>>;

    /// One hydrated key's value in the mirror: the bytes themselves, or only
    /// the fact that they exist and how many there are.
    ///
    /// `OnDisk` is what makes an index-only hydrate possible: `list`,
    /// `browser_entries` and sizes answer from it with no bytes in memory, and
    /// the bytes arrive later — on the first `read`, or from
    /// [`MirrorStore::prefetch`] in the background.
    #[derive(Clone, Debug, PartialEq, Eq)]
    // `OnDisk` is built only by an index-only backend: the tests' today, the
    // PLM's in S1.
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) enum Entry {
        Resident(String),
        OnDisk { bytes: u64 },
    }

    /// One row of a PLM index answer: the mirror key, its size and the hash
    /// of the document the server holds (sha256, hex — what
    /// [`crate::plm::content_hash`] computes of the same bytes).
    pub(crate) struct IndexRow {
        pub(crate) key: String,
        pub(crate) bytes: u64,
        pub(crate) content_hash: String,
    }

    impl Entry {
        /// The value's size in bytes, whether or not it is loaded.
        pub(crate) fn len(&self) -> u64 {
            match self {
                Entry::Resident(value) => value.len() as u64,
                Entry::OnDisk { bytes } => *bytes,
            }
        }
    }

    /// The key space a BACKEND key belongs to (see [`KeySpace`]), or `None` for
    /// an explorer directory row (`brep-app:dir:`), which only the file backends
    /// hold — a PLM user's folders are the workspace (S14), not store keys.
    /// A key this module did not mint counts as a document.
    #[cfg_attr(not(test), allow(dead_code))] // routed by S1's PLM session
    pub(crate) fn key_space(key: &str) -> Option<KeySpace> {
        if key.starts_with(DIR_PREFIX) || key.starts_with(FILE_PREFIX) {
            return None;
        }
        for name in super::PREFERENCE_KEYS.iter().chain(super::LOCAL_KEYS) {
            if key == MirrorStore::key(name) {
                return Some(KeySpace::of(name));
            }
        }
        Some(KeySpace::Documents)
    }

    /// Where a [`MirrorStore`]'s bytes actually live — the swappable persistence
    /// seam.
    ///
    /// The contract is deliberately narrow and platform-free: **string keys,
    /// string values, `String` errors, async everywhere**. No `JsValue`, no
    /// `web_sys` type, no IndexedDB concept crosses it, and the mirror above it
    /// knows nothing about how a key is stored. [`IdbBackend`](super::web_model)
    /// is the only implementation today; the intended SECOND one is a remote
    /// HTTP/AJAX backend that pushes and pulls the same key space to a central
    /// server, and it must be able to land without touching this module.
    ///
    /// The obligations an implementation carries:
    ///
    /// * **Per-key FIFO — the mirror's, unless the backend says it is its own.**
    ///   Two `put`s of the same key must land in call order, whatever order
    ///   their futures are polled in. IndexedDB gets this for free (a
    ///   `readwrite` transaction commits in creation order, and
    ///   [`IdbBackend`](super::web_model) creates the transaction and issues the
    ///   request synchronously inside `put`), and says so through
    ///   [`Self::orders_writes_per_key`]. Every other backend — an HTTP one has
    ///   no such guarantee — gets the mirror's per-key send queue: a key's next
    ///   `put`/`delete` is not even ISSUED until its previous one has settled.
    /// * **`load_index` or `load_all` hydrates the whole key space** — every key
    ///   is present in the answer; `load_index` may leave values
    ///   [`Entry::OnDisk`].
    /// * **`get` sees other clients' writes.** The mirror calls it to correct
    ///   itself after someone else wrote the key, and to load an `OnDisk`
    ///   entry, so it must read THROUGH any per-connection cache of the
    ///   implementation's own.
    ///
    /// ## Index hydration
    ///
    /// A full hydrate holds EVERY saved document resident for the session: a
    /// non-issue for a browser origin (IndexedDB is local, and still hydrates
    /// whole through the `load_index` default), untenable for a remote catalog
    /// of thousands of parts. So the mirror's value is an [`Entry`], a backend
    /// may answer [`Self::load_index`] with sizes instead of bytes, and the
    /// bytes arrive on demand ([`ModelStore::read`] asks for them) or in the
    /// background ([`MirrorStore::prefetch`]). All of it sits behind THIS trait
    /// and behind [`ModelStore`], so no call site moved.
    pub(crate) trait StoreBackend {
        /// A short human label for the storage panel header (see
        /// [`ModelStore::backend_label`]).
        fn label(&self) -> String;

        /// The signed-in client of a backend that talks to a PLM (see
        /// [`ModelStore::plm_client`]). `None` for every local backend.
        fn plm_client(&self) -> Option<std::rc::Rc<crate::plm::client::PlmClient>> {
            None
        }

        /// See [`ModelStore::plm_revision`]. `None` for every local backend.
        fn plm_revision(&self, key: &str) -> Option<crate::plm::client::IndexEntry> {
            let _ = key;
            None
        }

        /// See [`ModelStore::note_checked_out`].
        fn note_checked_out(&self, key: &str) {
            let _ = key;
        }

        /// See [`ModelStore::plm_written_by_us`].
        fn plm_written_by_us(&self, key: &str) -> bool {
            let _ = key;
            false
        }


        /// The index rows of `keys` (store keys, `part/<p>/rev/<r>`), as the
        /// LAZY entries the mirror reconciles on a feed move: `(mirror key,
        /// [`Entry::OnDisk`], content hash)`. A key the server no longer
        /// lists is absent from the answer. `Err` from a backend that keeps no
        /// index: the mirror then leaves its entries alone.
        fn index_rows(&self, keys: &[String]) -> BackendFuture<Vec<IndexRow>> {
            let _ = keys;
            Box::pin(async { Err("this store keeps no index".to_string()) })
        }

        /// The whole index as [`Self::index_rows`] answers it, for a stale
        /// feed (a resync): every document the server lists.
        fn index_all(&self) -> BackendFuture<Vec<IndexRow>> {
            Box::pin(async { Err("this store keeps no index".to_string()) })
        }

        /// Pull the entire key space, values included.
        fn load_all(&self) -> BackendFuture<Vec<(String, String)>>;

        /// Pull the entire key space as METADATA: every key, with its bytes
        /// where they are cheap and only its size ([`Entry::OnDisk`]) where they
        /// are not. Called ONCE, during the async boot, before any
        /// [`MirrorStore`] exists.
        ///
        /// The default is [`Self::load_all`] with every value resident — exactly
        /// the hydrate a local backend has always done. A remote backend
        /// overrides it (the PLM's `GET /api/store/index` IS this call).
        fn load_index(&self) -> BackendFuture<Vec<(String, Entry)>> {
            let all = self.load_all();
            Box::pin(async move {
                Ok(all
                    .await?
                    .into_iter()
                    .map(|(key, value)| (key, Entry::Resident(value)))
                    .collect())
            })
        }

        /// `true` when this backend ALREADY lands two writes of one key in call
        /// order without help (IndexedDB), so the mirror issues every write
        /// the moment it is made. The default, `false`, puts the backend behind
        /// the mirror's per-key send queue — the safe answer for a backend that
        /// has not thought about it.
        fn orders_writes_per_key(&self) -> bool {
            false
        }

        /// Read ONE key's CURRENT value straight from the backend — `None` when
        /// it is absent.
        ///
        /// This is the LIVE read, and it exists because the mirror is not the
        /// only writer of its key space: a SECOND TAB of the same origin holds
        /// its own mirror over the same IndexedDB (and a remote backend would
        /// have other clients still). Hydration alone therefore goes stale the
        /// moment someone else saves — the user's "I saved a part in one tab and
        /// the other tab cannot insert it until I reload". [`MirrorStore::refresh_key`]
        /// answers that by re-reading exactly the key that changed. It is also
        /// how an [`Entry::OnDisk`] value is loaded.
        ///
        /// REQUIRED rather than defaulted, for the reason
        /// [`ModelStore::mutation_generation`] is: a `None`-returning default
        /// would let a new backend compile while silently making every external
        /// change look like a deletion.
        fn get(&self, key: &str) -> BackendFuture<Option<String>>;

        /// Persist `value` under `key`, creating or overwriting.
        fn put(&self, key: &str, value: &str) -> BackendFuture<()>;

        /// [`Self::put`] only over the document whose content hash is
        /// `expected`. A backend that can tell refuses a newer one with an
        /// error starting [`CHANGED_ELSEWHERE`]; one that cannot just puts.
        fn put_if(&self, key: &str, value: &str, expected: &str) -> BackendFuture<()> {
            let _ = expected;
            self.put(key, value)
        }

        /// Delete `key`. Succeeding on an absent key is correct.
        fn delete(&self, key: &str) -> BackendFuture<()>;

        /// Commit a bounded file rename as one transaction. A failure must
        /// preserve the source keys; stores without this primitive refuse it.
        #[cfg(feature = "automation")]
        fn move_files(&self, _entries: Vec<(String, String, String)>) -> BackendFuture<()> {
            Box::pin(async { Err("atomic file moves are unsupported by this backend".into()) })
        }

    }

    /// A [`StoreBackend`] that sends each [`KeySpace`] to its own backend — the
    /// shape D1 gives a PLM session: documents to the store routes, preferences
    /// to the per-user store (P5), `@recovery` to the machine. Explorer
    /// directory rows travel with the documents, since only a file backend
    /// holds them; a documents backend with no folders refuses them itself.
    ///
    /// Hydration is the union of the three indexes. A key one backend returns
    /// that belongs to ANOTHER space is dropped rather than trusted: a backend
    /// is authoritative for its own space only.
    #[cfg_attr(not(test), allow(dead_code))] // composed by S1's PLM session
    pub(crate) struct KeySpaceRouter {
        pub(crate) documents: Rc<dyn StoreBackend>,
        pub(crate) preferences: Rc<dyn StoreBackend>,
        pub(crate) local: Rc<dyn StoreBackend>,
    }

    #[cfg_attr(not(test), allow(dead_code))]
    impl KeySpaceRouter {
        fn route(&self, key: &str) -> &Rc<dyn StoreBackend> {
            match key_space(key) {
                Some(KeySpace::Preferences) => &self.preferences,
                Some(KeySpace::Local) => &self.local,
                Some(KeySpace::Documents) | None => &self.documents,
            }
        }

        fn serves(space: KeySpace, key: &str) -> bool {
            match key_space(key) {
                Some(found) => found == space,
                None => space == KeySpace::Documents,
            }
        }

        fn spaces(&self) -> [(KeySpace, &Rc<dyn StoreBackend>); 3] {
            [
                (KeySpace::Documents, &self.documents),
                (KeySpace::Preferences, &self.preferences),
                (KeySpace::Local, &self.local),
            ]
        }
    }

    impl StoreBackend for KeySpaceRouter {
        fn label(&self) -> String {
            self.documents.label()
        }

        fn plm_client(&self) -> Option<std::rc::Rc<crate::plm::client::PlmClient>> {
            self.documents.plm_client()
        }

        fn plm_revision(&self, key: &str) -> Option<crate::plm::client::IndexEntry> {
            self.documents.plm_revision(key)
        }
        fn note_checked_out(&self, key: &str) {
            self.documents.note_checked_out(key)
        }
        fn plm_written_by_us(&self, key: &str) -> bool {
            self.documents.plm_written_by_us(key)
        }


        fn index_rows(&self, keys: &[String]) -> BackendFuture<Vec<IndexRow>> {
            self.documents.index_rows(keys)
        }
        fn index_all(&self) -> BackendFuture<Vec<IndexRow>> {
            self.documents.index_all()
        }

        fn load_all(&self) -> BackendFuture<Vec<(String, String)>> {
            let requests: Vec<_> = self
                .spaces()
                .into_iter()
                .map(|(space, backend)| (space, backend.load_all()))
                .collect();
            Box::pin(async move {
                let mut all = Vec::new();
                for (space, request) in requests {
                    all.extend(
                        request
                            .await?
                            .into_iter()
                            .filter(|(key, _)| Self::serves(space, key)),
                    );
                }
                Ok(all)
            })
        }

        fn load_index(&self) -> BackendFuture<Vec<(String, Entry)>> {
            let requests: Vec<_> = self
                .spaces()
                .into_iter()
                .map(|(space, backend)| (space, backend.load_index()))
                .collect();
            Box::pin(async move {
                let mut all = Vec::new();
                for (space, request) in requests {
                    all.extend(
                        request
                            .await?
                            .into_iter()
                            .filter(|(key, _)| Self::serves(space, key)),
                    );
                }
                Ok(all)
            })
        }

        fn orders_writes_per_key(&self) -> bool {
            self.spaces()
                .iter()
                .all(|(_, backend)| backend.orders_writes_per_key())
        }

        fn get(&self, key: &str) -> BackendFuture<Option<String>> {
            self.route(key).get(key)
        }

        fn put(&self, key: &str, value: &str) -> BackendFuture<()> {
            self.route(key).put(key, value)
        }

        fn put_if(&self, key: &str, value: &str, expected: &str) -> BackendFuture<()> {
            self.route(key).put_if(key, value, expected)
        }

        fn delete(&self, key: &str) -> BackendFuture<()> {
            self.route(key).delete(key)
        }
    }

    /// The backend installed when persistence could NOT be brought up (IndexedDB
    /// blocked in a private window, storage denied, the boot hydrate never ran).
    ///
    /// There is deliberately no quiet fallback to `localStorage`: a 5 MB backend
    /// silently standing in for a hundreds-of-megabytes one is the failure mode
    /// this whole change exists to end. Instead the session stays fully usable
    /// IN MEMORY — the mirror still holds everything written this session — while
    /// every write reports, loudly and repeatedly, that nothing is being saved.
    // Built by the browser's boot today; a native session falls back to the file stores instead.
    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    pub(crate) struct UnavailableBackend {
        reason: String,
    }

    // See `UnavailableBackend`.
    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    impl UnavailableBackend {
        pub(crate) fn new(reason: impl Into<String>) -> Self {
            Self {
                reason: reason.into(),
            }
        }
    }

    impl StoreBackend for UnavailableBackend {
        fn label(&self) -> String {
            format!("NOT SAVING — {} · use Download to keep your work", self.reason)
        }

        fn load_all(&self) -> BackendFuture<Vec<(String, String)>> {
            let reason = self.reason.clone();
            Box::pin(async move { Err(reason) })
        }

        fn get(&self, _key: &str) -> BackendFuture<Option<String>> {
            let reason = self.reason.clone();
            Box::pin(async move { Err(reason) })
        }

        fn put(&self, _key: &str, _value: &str) -> BackendFuture<()> {
            let reason = self.reason.clone();
            Box::pin(async move { Err(reason) })
        }

        fn delete(&self, _key: &str) -> BackendFuture<()> {
            let reason = self.reason.clone();
            Box::pin(async move { Err(reason) })
        }
    }

    /// What a backend's refusal starts with when it holds a newer document
    /// than the one a conditional write ([`StoreBackend::put_if`]) was based on.
    pub(crate) const CHANGED_ELSEWHERE: &str = "changed elsewhere: ";

    /// Persistence failures that happened AFTER the synchronous `write` returned
    /// `Ok` — the price of write-behind. Nothing is lost mid-session (the mirror
    /// holds it), but the user MUST learn that it did not persist, so the log is
    /// drained into the toast overlay every frame.
    ///
    /// The cursor (rather than a `Vec::drain`) keeps the full history addressable
    /// for the `__brepStoreErrors` verification hook while still handing the UI
    /// each message exactly once.
    pub(crate) struct ErrorLog {
        log: RefCell<Vec<String>>,
        drained: Cell<usize>,
        /// The documents whose write failed, not yet taken by the frame loop,
        /// which marks their tabs unsaved again ([`ModelStore::take_failed_writes`]).
        failed_writes: RefCell<Vec<String>>,
        /// Keys whose LAST write failed: the mirror holds what was sent (this
        /// session reads it), the backend does not ([`ModelStore::write_failed`]);
        /// with the content hash of the backend's document that write was
        /// based on (empty: unknown), for the retry's `If-Match`.
        unsynced: RefCell<BTreeMap<String, String>>,
        /// Per key, the base of the write last issued.
        bases: RefCell<BTreeMap<String, String>>,
        /// Wakes the reactive frame loop so a failure recorded from an async
        /// callback is toasted THIS frame instead of waiting for stray input.
        wake: Option<Rc<dyn Fn()>>,
    }

    impl ErrorLog {
        fn new(wake: Option<Rc<dyn Fn()>>) -> Self {
            Self {
                log: RefCell::new(Vec::new()),
                drained: Cell::new(0),
                failed_writes: RefCell::new(Vec::new()),
                unsynced: RefCell::new(BTreeMap::new()),
                bases: RefCell::new(BTreeMap::new()),
                wake,
            }
        }

        /// Record one failure. An identical message that is still UNDRAINED is
        /// collapsed (a burst of failing writes shows one toast, not six); once
        /// the UI has shown it, the same message can be recorded again — every
        /// failed save is reported.
        pub(crate) fn record(&self, message: String) {
            {
                let mut log = self.log.borrow_mut();
                let undrained = log.len() > self.drained.get();
                if undrained && log.last().map(|last| *last == message).unwrap_or(false) {
                    return;
                }
                log.push(message);
                if log.len() > MAX_ERRORS {
                    log.remove(0);
                    self.drained.set(self.drained.get().saturating_sub(1));
                }
            }
            if let Some(wake) = &self.wake {
                wake();
            }
        }

        /// The write of document `name` failed: besides its message, the frame
        /// loop learns WHICH document, so its tab reads unsaved again.
        pub(crate) fn record_failed_write(&self, name: &str) {
            let mut failed = self.failed_writes.borrow_mut();
            if !failed.iter().any(|n| n == name) {
                failed.push(name.to_string());
            }
        }

        fn take_failed_writes(&self) -> Vec<String> {
            std::mem::take(&mut *self.failed_writes.borrow_mut())
        }

        /// A write of `key` is issued, based on the backend's document with
        /// content hash `base` (empty: unknown).
        fn note_base(&self, key: &str, base: String) {
            self.bases.borrow_mut().insert(key.to_string(), base);
        }

        /// A write of `key` settled. Failed, the key is unsynced, keeping the
        /// base of its FIRST failed write (the backend's document before this
        /// session's unconfirmed writes); landed, or refused because the
        /// backend holds a newer document (`refused`), it is not.
        fn mark_unsynced(&self, key: &str, failed: bool) {
            let mut unsynced = self.unsynced.borrow_mut();
            if failed {
                let base = self.bases.borrow().get(key).cloned().unwrap_or_default();
                unsynced.entry(key.to_string()).or_insert(base);
            } else {
                unsynced.remove(key);
            }
        }

        fn unsynced(&self, key: &str) -> Option<String> {
            self.unsynced.borrow().get(key).cloned()
        }

        /// Messages recorded since the last drain (what the UI has not shown yet).
        fn drain(&self) -> Vec<String> {
            let log = self.log.borrow();
            let from = self.drained.get().min(log.len());
            self.drained.set(log.len());
            log[from..].to_vec()
        }

        /// Every message recorded this session (verification hook).
        // The browser's `__brepStoreErrors` verification hook.
        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        fn all(&self) -> Vec<String> {
            self.log.borrow().clone()
        }
    }

    /// Drive one write-behind push to completion.
    ///
    /// wasm: hand it to the browser's microtask queue, which is the whole point —
    /// the caller's `write` already returned. Native: the frame-driven executor
    /// ([`crate::plm::native`]), the same shape — polled once at once (so a
    /// backend whose futures are already resolved finishes inside `write`, as
    /// every test that does not care about timing assumes), parked if still
    /// pending, and polled again once its waker fires and the frame loop (or a
    /// test's [`test_executor::drive`]) runs the queue. Keeping the shape
    /// identical means the native tests exercise the REAL write-behind path
    /// (spawn, await, record the error) rather than a synchronous stand-in — and
    /// the parking is what lets a test hold one write open and watch what the
    /// per-key queue does with the next.
    #[cfg(target_arch = "wasm32")]
    fn spawn(task: impl Future<Output = ()> + 'static) {
        super::spawn_waking(task);
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn spawn(task: impl Future<Output = ()> + 'static) {
        crate::plm::native::spawn(task);
    }

    /// [`spawn`] for one document's write: natively the task is tagged with
    /// the document's store name, so `settle` on another document can leave
    /// it out (`plm::native::pending_except`).
    fn spawn_for(name: &str, task: impl Future<Output = ()> + 'static) {
        #[cfg(not(target_arch = "wasm32"))]
        crate::plm::native::tagged(name, || spawn(task));
        #[cfg(target_arch = "wasm32")]
        {
            let _ = name;
            spawn(task);
        }
    }


    /// A synchronous [`ModelStore`] over an asynchronous [`StoreBackend`]: the
    /// hydrated mirror plus write-behind. Cheap to clone — every field is shared,
    /// so a clone is another handle on the SAME session state (used by the
    /// verification hooks).
    #[derive(Clone)]
    pub(crate) struct MirrorStore {
        /// The whole key space, keyed EXACTLY as the backend keys it. A value
        /// is [`Entry::OnDisk`] until something asks for its bytes.
        entries: Rc<RefCell<BTreeMap<String, Entry>>>,
        /// The explorer's current virtual directory (`/` or `/models/...`).
        browser_dir: Rc<RefCell<String>>,
        backend: Rc<dyn StoreBackend>,
        errors: Rc<ErrorLog>,
        /// Pushes issued but not yet settled. Zero means everything written so
        /// far is durable — which is what makes a "save, reload, still there"
        /// check non-racy (see the `__brepStorePending` hook).
        pending: Rc<Cell<usize>>,
        /// See [`ModelStore::mutation_generation`]. SHARED like every other
        /// field: a clone is another handle on the same session state, and the
        /// `__brepStoreWrite` verification hook holds one — a write through
        /// that hook has to move the generation the app reads.
        mutations: Rc<Cell<u64>>,
        /// How many of our OWN pushes are still in flight, PER KEY. Used by
        /// [`Self::refresh_key`] to leave a key alone while this session is
        /// mid-write on it: pulling another tab's value in on top of a save we
        /// have already returned `Ok` for would show the user someone else's
        /// bytes under their own file name.
        in_flight: Rc<RefCell<BTreeMap<String, usize>>>,
        /// Repaint the reactive frame loop. The `ErrorLog` holds this for write
        /// failures; the store needs its own handle because an EXTERNAL change
        /// arrives on an async callback too, and a list that updates only when
        /// the user happens to move the mouse is the stale list all over again.
        wake: Option<Rc<dyn Fn()>>,
        /// `OnDisk` keys whose bytes have been asked of the backend and not yet
        /// answered, so a second `read` of one does not ask again.
        loading: Rc<RefCell<BTreeSet<String>>>,
        /// The per-key send queue (see [`StoreBackend::orders_writes_per_key`]):
        /// for each key with a write in flight, the writes made after it, not
        /// yet issued. A key is present exactly while its drain task runs.
        queues: Rc<RefCell<BTreeMap<String, VecDeque<QueuedWrite>>>>,
        /// A monotonic clock of authority: every local mutation of a key and
        /// every index request issued takes the next tick.
        clock: Rc<Cell<u64>>,
        /// Per key, the tick of the authority that last set it here — a local
        /// write, delete, remembered save, loaded body, or the ISSUE tick of
        /// the index answer applied to it. An index answer applies to a key
        /// only if it was issued after that tick (see [`Self::reconcile`]).
        freshness: Rc<RefCell<BTreeMap<String, u64>>>,
        /// A whole-index answer also speaks for keys never seen locally.
        full_index_authority: Rc<Cell<u64>>,
        /// The explorer's last listing and what it was taken from: an open
        /// Insert or Open dialog lists the folder every frame, and walking a
        /// 5,000-part key space each time was the dialog's frame cost.
        listing: Rc<RefCell<Option<(ListingKey, Vec<BrowserEntry>)>>>,
    }

    /// What a folder listing of [`MirrorStore`] depends on: the folder, the
    /// extensions asked for, and the key space as its mutation count, its
    /// size and its byte total say (a body that loads keeps its count but
    /// may move its size).
    #[derive(Clone, PartialEq)]
    struct ListingKey {
        dir: String,
        extensions: Vec<String>,
        mutations: u64,
        keys: usize,
        bytes: u64,
    }

    /// A write the per-key queue holds back: the document name its failure is
    /// reported under, and the backend call, made only when its turn comes.
    type QueuedWrite = (String, Box<dyn FnOnce() -> BackendFuture<()>>);

    impl MirrorStore {
        /// Build the session store from an already-hydrated key space.
        /// `wake` (`None` off-browser) is called when a write-behind failure is
        /// recorded, to repaint the reactive frame loop.
        // The browser's boot and the tests; the native boot hydrates from an index.
        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        pub(crate) fn new(
            backend: Rc<dyn StoreBackend>,
            entries: Vec<(String, String)>,
            wake: Option<Rc<dyn Fn()>>,
        ) -> Self {
            Self::from_index(
                backend,
                entries
                    .into_iter()
                    .map(|(key, value)| (key, Entry::Resident(value)))
                    .collect(),
                wake,
            )
        }

        /// Build the session store from an INDEX ([`StoreBackend::load_index`]):
        /// every key present, some values only [`Entry::OnDisk`].
        pub(crate) fn from_index(
            backend: Rc<dyn StoreBackend>,
            entries: Vec<(String, Entry)>,
            wake: Option<Rc<dyn Fn()>>,
        ) -> Self {
            Self {
                entries: Rc::new(RefCell::new(entries.into_iter().collect())),
                browser_dir: Rc::new(RefCell::new("/models".into())),
                backend,
                errors: Rc::new(ErrorLog::new(wake.clone())),
                pending: Rc::new(Cell::new(0)),
                mutations: Rc::new(Cell::new(0)),
                in_flight: Rc::new(RefCell::new(BTreeMap::new())),
                wake,
                loading: Rc::new(RefCell::new(BTreeSet::new())),
                queues: Rc::new(RefCell::new(BTreeMap::new())),
                clock: Rc::new(Cell::new(0)),
                freshness: Rc::new(RefCell::new(BTreeMap::new())),
                full_index_authority: Rc::new(Cell::new(0)),
                listing: Rc::new(RefCell::new(None)),
            }
        }
        /// The next tick of the authority clock.
        fn tick(&self) -> u64 {
            let next = self.clock.get() + 1;
            self.clock.set(next);
            next
        }
        /// A local authority over `key` now: later index answers that were
        /// issued before this cannot touch it.
        fn stamp_local(&self, key: &str) {
            let tick = self.tick();
            self.freshness.borrow_mut().insert(key.to_string(), tick);
        }

        /// The persisted key for a document/reserved name. UNCHANGED from the
        /// `localStorage` implementation this replaced, so an existing origin's
        /// data keeps its identity.
        pub(crate) fn key(name: &str) -> String {
            match name {
                SETTINGS_KEY => "brep-app:settings".into(),
                FEATURE_PALETTE_DISPLAY_KEY => "brep-app:feature_palette_display".into(),
                DOCK_LAYOUT_KEY => "brep-app:dock_layout".into(),
                PINNED_KEY => "brep-app:pinned".into(),
                RECOVERY_KEY => "brep-app:recovery".into(),
                // Desktop-only today (the web build cannot read a KiCad
                // library), but a reserved name that fell through to the
                // document arm would key as `brep-app:model:@kicad_library` and
                // LIST as a document the day anything wrote it here.
                KICAD_LIBRARY_KEY => "brep-app:kicad_library".into(),
                super::PART_LIBRARY_KEY => "brep-app:part_library".into(),
                crate::panels::cam_library::CAM_TOOL_LIBRARY_KEY => "brep-app:cam_tools".into(),
                super::RECENT_DOCUMENTS_KEY => "brep-app:recent_documents".into(),
                super::RECENT_THUMBNAILS_KEY => "brep-app:recent_thumbnails".into(),
                super::RECENT_LABELS_KEY => "brep-app:recent_labels".into(),
                PLM_IMPORT_KEY => "brep-app:plm_import".into(),
                super::PLUGINS_KEY => "brep-app:plugins".into(),
                super::JAVASCRIPT_DRAFT_KEY => "brep-app:javascript_draft".into(),
                _ => format!("{PREFIX}{}", Self::model_relative(name)),
            }
        }

        /// A document name reduced to its store-relative form: no leading `/`, no
        /// `/models` root, no model extension.
        fn model_relative(name: &str) -> String {
            let name = name
                .trim_start_matches('/')
                .strip_prefix("models/")
                .unwrap_or_else(|| name.trim_start_matches('/'));
            // The key drops ONLY the normal extension (an existing origin's
            // keys keep their identity); a family or template keeps its own,
            // lowercased, so `bolt` the part and `bolt.fbrep` the family are
            // two keys.
            let name = name.trim_matches('/');
            match crate::document_class::DocumentClass::of_name(name) {
                Some(crate::document_class::DocumentClass::Normal) => {
                    crate::document_class::strip_class_extension(name).to_string()
                }
                Some(_) => super::model_file_name(name),
                None => name.to_string(),
            }
        }

        fn virtual_model_path(relative: &str) -> String {
            format!("/models/{}", super::model_file_name(relative.trim_matches('/')))
        }

        fn child_path(parent: &str, child: &str) -> String {
            if parent == "/" {
                format!("/{child}")
            } else {
                format!("{}/{child}", parent.trim_end_matches('/'))
            }
        }

        /// Hand one backend write to the executor, counting it in `pending` (and
        /// under its KEY in `in_flight`) and routing its eventual failure to the
        /// error log.
        ///
        /// `request` is the backend call itself, not its future: behind the
        /// per-key send queue it is made only once every earlier write of the
        /// same key has SETTLED, which is the FIFO an HTTP backend cannot give
        /// itself. A backend that orders its own writes
        /// ([`StoreBackend::orders_writes_per_key`]) has it called at once, so
        /// IndexedDB creates its transaction inside `write` exactly as before.
        fn push(
            &self,
            name: &str,
            key: &str,
            request: impl FnOnce() -> BackendFuture<()> + 'static,
        ) {
            self.pending.set(self.pending.get() + 1);
            *self.in_flight.borrow_mut().entry(key.to_string()).or_insert(0) += 1;
            if self.backend.orders_writes_per_key() {
                let settle = self.settler(key);
                let tag = name;
                let name = name.to_string();
                let request = request();
                spawn_for(tag, async move { settle(&name, request.await) });
                return;
            }
            {
                let mut queues = self.queues.borrow_mut();
                if let Some(queue) = queues.get_mut(key) {
                    // A write of this key is still open: this one waits its turn.
                    queue.push_back((name.to_string(), Box::new(request)));
                    return;
                }
                queues.insert(key.to_string(), VecDeque::new());
            }
            // Nothing ahead of it: issue now, then drain whatever queues behind.
            let settle = self.settler(key);
            let queues = self.queues.clone();
            let key = key.to_string();
            let first = (name.to_string(), request());
            spawn_for(name, async move {
                let (name, request) = first;
                settle(&name, request.await);
                loop {
                    let next = {
                        let mut queues = queues.borrow_mut();
                        let next = queues.get_mut(&key).and_then(VecDeque::pop_front);
                        if next.is_none() {
                            queues.remove(&key);
                        }
                        next
                    };
                    let Some((name, request)) = next else {
                        break;
                    };
                    // A failed write does not cancel the next: each is its own
                    // save, and each failure is reported under its own name.
                    settle(&name, request().await);
                }
            });
        }

        /// What one settled write does to the session's books: out of
        /// `pending` and `in_flight`, and into the error log if it failed.
        fn settler(&self, key: &str) -> impl Fn(&str, Result<(), String>) + 'static {
            let pending = self.pending.clone();
            let in_flight = self.in_flight.clone();
            let errors = self.errors.clone();
            let entries = self.entries.clone();
            let key = key.to_string();
            move |name, outcome| {
                pending.set(pending.get().saturating_sub(1));
                {
                    let mut in_flight = in_flight.borrow_mut();
                    if let Some(count) = in_flight.get_mut(&key) {
                        *count -= 1;
                        if *count == 0 {
                            in_flight.remove(&key);
                        }
                    }
                }
                match outcome {
                    Err(message) if message.starts_with(CHANGED_ELSEWHERE) => {
                        // The backend refused it because it holds a newer
                        // document than the one this write was based on: not
                        // ours any more. The mirror forgets what was sent, so
                        // the next read takes the newer document and a Save
                        // asks as for any document changed elsewhere.
                        errors.mark_unsynced(&key, false);
                        if let Some(entry) = entries.borrow_mut().get_mut(&key) {
                            let bytes = match entry {
                                Entry::Resident(text) => text.len() as u64,
                                Entry::OnDisk { bytes } => *bytes,
                            };
                            *entry = Entry::OnDisk { bytes };
                        }
                        errors.record_failed_write(name);
                        errors.record(format!("'{name}' was NOT saved: {}", &message[CHANGED_ELSEWHERE.len()..]));
                    }
                    Err(message) => {
                        errors.record_failed_write(name);
                        errors.mark_unsynced(&key, true);
                        errors.record(format!("'{name}' was NOT saved: {message}"));
                    }
                    Ok(()) => errors.mark_unsynced(&key, false),
                }
            }
        }

        /// Fold ONE externally-changed key into the mirror: `Some` is the value
        /// the backend now holds, `None` means it is gone.
        ///
        /// A change that is not a change (the value we already had) stops here —
        /// no generation bump, no repaint — so an echo costs nothing. A real one
        /// moves [`ModelStore::mutation_generation`], which is exactly what that
        /// counter promises ("every mutation that landed, WHOEVER made it") and
        /// what relights the outdated-components badge on an assembly whose part
        /// was just re-saved in another tab.
        // The browser's other-tab channel today; natively, the PLM change feed (S1).
        /// Fold an index answer into the entries. `asked`: the mirror keys a
        /// feed move named (a key missing from the answer was deleted on the
        /// server); `None`: the answer is the WHOLE index (a stale-feed
        /// resync), so every model key it does not list was deleted.
        ///
        /// The ordering policy, per key: an answer applies only if it was
        /// ISSUED (`issued`, the clock tick taken before the request left)
        /// after the authority that last set the key here — a local write or
        /// delete, a remembered save, a loaded body, or a newer answer. So an
        /// answer that left before a save and lands after it cannot evict the
        /// saved copy or delete the saved key, even with nothing in flight
        /// any more; and two answers landing out of order leave the newer
        /// one's result standing. A key with a write in flight or queued is
        /// skipped as well. A resident entry whose bytes hash to the row's
        /// content hash is left alone (the server holds what this app holds).
        /// Everything else becomes the server's row, lazily: a resident copy
        /// the server has moved on from is re-read on its next `read` (no
        /// body is fetched here), and an open document's unsaved edits live in
        /// its tab, not here. Returns whether anything changed.
        pub(crate) fn reconcile(&self, asked: Option<&[String]>, rows: Vec<IndexRow>, issued: u64) -> bool {
            let busy = |key: &str| {
                self.in_flight.borrow().contains_key(key)
                    || self.queues.borrow().contains_key(key)
                    || self.full_index_authority.get() >= issued
                    || self.freshness.borrow().get(key).is_some_and(|&tick| tick >= issued)
            };
            let listed: BTreeSet<&str> = rows.iter().map(|row| row.key.as_str()).collect();
            let mut changed = false;
            {
                let mut entries = self.entries.borrow_mut();
                let gone: Vec<String> = match asked {
                    Some(asked) => asked.iter().filter(|key| !listed.contains(key.as_str())).cloned().collect(),
                    None => entries
                        .keys()
                        .filter(|key| key.starts_with(PREFIX) && !listed.contains(key.as_str()))
                        .cloned()
                        .collect(),
                };
                for key in gone {
                    if busy(&key) {
                        continue;
                    }
                    self.freshness.borrow_mut().insert(key.clone(), issued);
                    changed |= entries.remove(&key).is_some();
                }
                for row in rows {
                    if busy(&row.key) {
                        continue;
                    }
                    self.freshness.borrow_mut().insert(row.key.clone(), issued);
                    let same = match entries.get(&row.key) {
                        Some(Entry::Resident(held)) => {
                            crate::plm::content_hash(held.as_bytes()) == row.content_hash
                        }
                        Some(Entry::OnDisk { bytes }) => *bytes == row.bytes,
                        None => false,
                    };
                    if same {
                        continue;
                    }
                    entries.insert(row.key, Entry::OnDisk { bytes: row.bytes });
                    changed = true;
                }
            }
            if asked.is_none() {
                self.full_index_authority.set(self.full_index_authority.get().max(issued));
            }
            if changed {
                self.mutations.set(self.mutations.get().wrapping_add(1));
                if let Some(wake) = &self.wake {
                    wake();
                }
            }
            changed
        }

        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        pub(crate) fn apply_external(&self, key: &str, value: Option<String>) {
            self.stamp_local(key);
            let changed = {
                let mut entries = self.entries.borrow_mut();
                match value {
                    Some(value) => {
                        let same = matches!(entries.get(key), Some(Entry::Resident(held)) if *held == value);
                        if same {
                            false
                        } else {
                            entries.insert(key.to_string(), Entry::Resident(value));
                            true
                        }
                    }
                    None => entries.remove(key).is_some(),
                }
            };
            if !changed {
                return;
            }
            self.mutations.set(self.mutations.get().wrapping_add(1));
            if let Some(wake) = &self.wake {
                wake();
            }
        }

        /// Re-read `key` from the backend and fold the result in — the LIVE read
        /// behind the mirror, driven by whatever tells this session that someone
        /// else wrote (on the web, the `brep-app:store` broadcast in
        /// [`web_model`](super::web_model)).
        ///
        /// A key this session is itself mid-write on is left ALONE: our own
        /// `write` already returned `Ok` against the mirror, and racing another
        /// tab's older bytes in on top of it would replace the user's save with a
        /// stranger's under the same name. Skipping costs no correctness. Which
        /// of two simultaneous saves of one file wins is settled by the backend's
        /// own ordering (IndexedDB commits same-store transactions in creation
        /// order), and it settles the same way for the mirror: if our put was
        /// created last it lands last, so the mirror already holds what the
        /// backend ends up holding — and the OTHER tab hears our commit and
        /// corrects itself.
        // See `apply_external`.
        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        pub(crate) fn refresh_key(&self, key: String) {
            if self.in_flight.borrow().contains_key(&key) {
                return;
            }
            let store = self.clone();
            let request = self.backend.get(&key);
            spawn(async move {
                match request.await {
                    Ok(value) => store.apply_external(&key, value),
                    // A failed re-read leaves the mirror as it was. It is NOT a
                    // persistence failure — nothing of the user's was lost — so it
                    // does not go to the toast channel; the stale row is the cost,
                    // and the next write to that key notifies again.
                    Err(_) => {}
                }
            });
        }

        /// Seed the log with a boot-time failure so the very first frame toasts it.
        // The browser's boot notice; the native boot reports through the file store it falls back to.
        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        pub(crate) fn report(&self, message: String) {
            self.errors.record(message);
        }

        /// Backend pushes issued but not yet settled (verification hook).
        pub(crate) fn pending(&self) -> usize {
            self.pending.get()
        }

        /// Every persistence failure this session (verification hook).
        // Browser verification hooks.
        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        pub(crate) fn error_history(&self) -> Vec<String> {
            self.errors.all()
        }

        /// Byte length of a stored document, or `None` if absent (verification
        /// hook — a multi-megabyte payload is not worth marshalling into JS just
        /// to measure it).
        // Browser verification hooks.
        #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
        pub(crate) fn len_of(&self, name: &str) -> Option<usize> {
            self.entries.borrow().get(&Self::key(name)).map(|v| v.len() as usize)
        }

        /// Ask the backend for ONE `OnDisk` key's bytes, unless that is already
        /// asked. The answer lands through [`Self::resolve`].
        fn load(&self, key: &str) {
            if !self.loading.borrow_mut().insert(key.to_string()) {
                return;
            }
            let store = self.clone();
            let key = key.to_string();
            let issued = self.tick();
            let request = self.backend.get(&key);
            spawn(async move {
                let outcome = request.await;
                store.loading.borrow_mut().remove(&key);
                store.resolve(&key, outcome, issued);
            });
        }

        /// Fold a loaded `OnDisk` value in — ONLY if the entry is still
        /// `OnDisk`. A write or a remove that happened while the bytes were on
        /// their way is newer than them, and wins.
        ///
        /// A failed load leaves the entry `OnDisk`, so the next `read` asks
        /// again. Like a failed refresh it does not toast: nothing of the
        /// user's was lost (S1 owns how a transport failure is shown).
        fn resolve(&self, key: &str, outcome: Result<Option<String>, String>, issued: u64) {
            let Ok(value) = outcome else {
                return;
            };
            // An index answered after this body request may name a newer
            // document while leaving the entry OnDisk (even at the same size).
            // Its authority also outranks this response; discard it so a next
            // demand read can fetch the current body.
            if self.full_index_authority.get() > issued
                || self.freshness.borrow().get(key).is_some_and(|&tick| tick > issued) {
                return;
            }
            {
                let mut entries = self.entries.borrow_mut();
                if !matches!(entries.get(key), Some(Entry::OnDisk { .. })) {
                    return;
                }
                self.stamp_local(key);
                match value {
                    Some(value) => entries.insert(key.to_string(), Entry::Resident(value)),
                    // Listed, then gone before we read it: the backend is
                    // authoritative, the listing was stale.
                    None => entries.remove(key),
                };
            }
            self.mutations.set(self.mutations.get().wrapping_add(1));
            if let Some(wake) = &self.wake {
                wake();
            }
        }


    }

    impl MirrorStore {
        /// The explorer's listing of the current folder, read from the whole key
        /// space ([`ModelStore::browser_entries`] caches it).
        fn list_folder(&self, extensions: &[&str]) -> Vec<BrowserEntry> {
            let current = self.browser_dir.borrow().clone();
            if current == "/" {
                return vec![BrowserEntry {
                    name: "models".into(),
                    identity: "/models".into(),
                    is_dir: true,
                    size: None,
                    modified: None,
                }];
            }
            let relative_dir = current
                .strip_prefix("/models")
                .unwrap_or("")
                .trim_matches('/');
            let prefix = if relative_dir.is_empty() {
                String::new()
            } else {
                format!("{relative_dir}/")
            };
            let wanted: Vec<String> = extensions
                .iter()
                .map(|extension| extension.trim_start_matches('.').to_ascii_lowercase())
                .collect();
            let mut entries: BTreeMap<String, BrowserEntry> = BTreeMap::new();
            for (key, value) in self.entries.borrow().iter() {
                let (item, is_model) = if let Some(item) = key.strip_prefix(PREFIX) {
                    (item, true)
                } else if let Some(item) = key.strip_prefix(DIR_PREFIX) {
                    (item.trim_end_matches('/'), false)
                } else {
                    continue;
                };
                let Some(rest) = item.strip_prefix(&prefix) else {
                    continue;
                };
                if rest.is_empty() {
                    continue;
                }
                if let Some((child, _)) = rest.split_once('/') {
                    entries
                        .entry(child.to_string())
                        .or_insert_with(|| BrowserEntry {
                            name: child.to_string(),
                            identity: Self::child_path(&current, child),
                            is_dir: true,
                            size: None,
                            modified: None,
                        });
                } else if is_model {
                    let name = super::model_file_name(rest);
                    let lower = name.to_ascii_lowercase();
                    if wanted.is_empty()
                        || wanted
                            .iter()
                            .any(|extension| lower.ends_with(&format!(".{extension}")))
                    {
                        // Size = the mirrored JSON's byte length. `modified` stays
                        // None: the key space carries values, not timestamps.
                        entries.insert(
                            name.clone(),
                            BrowserEntry {
                                name,
                                identity: Self::virtual_model_path(item),
                                is_dir: false,
                                size: Some(value.len()),
                                modified: None,
                            },
                        );
                    }
                } else {
                    entries
                        .entry(rest.to_string())
                        .or_insert_with(|| BrowserEntry {
                            name: rest.to_string(),
                            identity: Self::child_path(&current, rest),
                            is_dir: true,
                            size: None,
                            modified: None,
                        });
                }
            }
            let mut entries: Vec<_> = entries.into_values().collect();
            entries.sort_by(|a, b| b.is_dir.cmp(&a.is_dir).then_with(|| a.name.cmp(&b.name)));
            entries
        }
    }

    impl ModelStore for MirrorStore {
        #[cfg(feature = "automation")]
        fn files(&self, request: &brep_mcp_core::files::Request) -> Result<brep_mcp_core::files::Reply, String> {
            brep_mcp_core::files::execute(self, request)
        }
        #[cfg(feature = "automation")]
        fn files_settled(&self, request: &brep_mcp_core::files::Request) -> Option<Result<(), String>> { self.file_settlement(request) }

        fn backend_label(&self) -> String {
            self.backend.label()
        }

        fn plm_client(&self) -> Option<std::rc::Rc<crate::plm::client::PlmClient>> {
            self.backend.plm_client()
        }

        fn plm_revision(&self, key: &str) -> Option<crate::plm::client::IndexEntry> {
            self.backend.plm_revision(key)
        }
        fn note_checked_out(&self, key: &str) {
            self.backend.note_checked_out(key)
        }
        fn plm_written_by_us(&self, key: &str) -> bool {
            self.backend.plm_written_by_us(key)
        }

        /// A feed move: what the server now lists for `keys` — or, `stale`,
        /// for everything — is folded into the entries as LAZY `OnDisk`
        /// rows, so a document another client, the web app or Generate made
        /// after this app booted is listed and opens without a reload (bodies
        /// load on demand, as at boot). See [`Self::reconcile`] for what is
        /// never touched.
        fn refresh_plm_index(&self, keys: &[String], stale: bool) {
            // A backend that keeps no index answers `Err` and nothing moves.
            if !stale && keys.is_empty() {
                return;
            }
            let store = self.clone();
            // The answer speaks for the server AS OF NOW: ticked before the
            // request leaves, so anything local that happens while it is on
            // the wire outranks it.
            let issued = self.tick();
            if stale {
                let request = self.backend.index_all();
                spawn(async move {
                    if let Ok(rows) = request.await {
                        store.reconcile(None, rows, issued);
                    }
                });
            } else {
                let asked: Vec<String> = keys.iter().map(|key| format!("{PREFIX}{key}")).collect();
                let request = self.backend.index_rows(keys);
                spawn(async move {
                    if let Ok(rows) = request.await {
                        store.reconcile(Some(&asked), rows, issued);
                    }
                });
            }
        }
        fn remember_saved_document(&self, name: &str, contents: &str) {
            let key = Self::key(name);
            self.stamp_local(&key);
            self.entries.borrow_mut().insert(key, Entry::Resident(contents.into()));
            self.mutations.set(self.mutations.get().wrapping_add(1));
        }

        fn list(&self) -> Vec<String> {
            // `BTreeMap` iterates in key order, so the names come out sorted.
            self.entries
                .borrow()
                .keys()
                .filter_map(|key| key.strip_prefix(PREFIX).map(str::to_string))
                .collect()
        }

        fn read(&self, name: &str) -> Option<String> {
            let key = Self::key(name);
            let held = self.entries.borrow().get(&key).cloned();
            match held {
                Some(Entry::Resident(value)) => Some(value),
                // Listed but not loaded: ask for it and answer `None` NOW — the
                // API is synchronous. The bytes land through `resolve`, which
                // moves the generation and wakes the frame, so a caller keyed on
                // the generation reads again. `residency` tells the two `None`s
                // apart.
                Some(Entry::OnDisk { .. }) => {
                    self.load(&key);
                    None
                }
                None => None,
            }
        }

        fn canonical_identity(&self, name: &str) -> String {
            // The explorer's spelling of a document key (`browser_entries`);
            // a reserved name has no other spelling.
            match Self::key(name).strip_prefix(PREFIX) {
                Some(relative) => Self::virtual_model_path(relative),
                None => name.to_string(),
            }
        }

        fn canonicalizer(&self) -> super::Canonicalizer {
            std::rc::Rc::new(|name| match Self::key(name).strip_prefix(PREFIX) {
                Some(relative) => Self::virtual_model_path(relative),
                None => name.to_string(),
            })
        }

        fn residency(&self, name: &str) -> Residency {
            match self.entries.borrow().get(&Self::key(name)) {
                Some(Entry::Resident(_)) => Residency::Resident,
                Some(Entry::OnDisk { .. }) => Residency::OnDisk,
                None => Residency::Absent,
            }
        }

        fn write(&self, name: &str, contents: &str) -> Result<(), String> {
            let key = Self::key(name);
            // What the backend holds as this write leaves (a PLM revision's
            // content hash): the base a retry sends if the write fails.
            let base = crate::plm::bom::revision_of_document(name)
                .and_then(|(part, revision)| self.plm_revision(&crate::plm::identity::document_key(&part, &revision)))
                .map(|row| row.content_hash)
                .unwrap_or_default();
            self.errors.note_base(&key, base);
            self.stamp_local(&key);
            self.entries
                .borrow_mut()
                .insert(key.clone(), Entry::Resident(contents.to_string()));
            // The mirror is authoritative for this session, so `Ok` is honest:
            // every subsequent read sees the new bytes. Durability is the
            // backend's job and its failure arrives via `take_persistence_errors`.
            let backend = self.backend.clone();
            let (put_key, contents) = (key.clone(), contents.to_string());
            self.push(name, &key, move || backend.put(&put_key, &contents));
            self.mutations.set(self.mutations.get().wrapping_add(1));
            Ok(())
        }

        fn write_if(&self, name: &str, contents: &str, expected: &str) -> Result<(), String> {
            let key = Self::key(name);
            self.errors.note_base(&key, expected.to_string());
            self.stamp_local(&key);
            self.entries
                .borrow_mut()
                .insert(key.clone(), Entry::Resident(contents.to_string()));
            let backend = self.backend.clone();
            let (put_key, contents, expected) = (key.clone(), contents.to_string(), expected.to_string());
            self.push(name, &key, move || backend.put_if(&put_key, &contents, &expected));
            self.mutations.set(self.mutations.get().wrapping_add(1));
            Ok(())
        }

        fn remove(&self, name: &str) -> Result<(), String> {
            let key = Self::key(name);
            self.stamp_local(&key);
            // The backend delete is pushed either way (the mirror may be
            // ahead of it), but only a delete that found something COUNTS —
            // the same rule `FileModelStore::remove` keeps.
            let existed = self.entries.borrow_mut().remove(&key).is_some();
            let backend = self.backend.clone();
            let delete_key = key.clone();
            self.push(name, &key, move || backend.delete(&delete_key));
            if existed {
                self.mutations.set(self.mutations.get().wrapping_add(1));
            }
            Ok(())
        }

        // `browser_write` needs no bump of its own: it routes through `write`.
        fn mutation_generation(&self) -> u64 {
            self.mutations.get()
        }

        fn pending_writes(&self) -> usize {
            self.pending()
        }

        fn pending_writes_except(&self, names: &[&str]) -> usize {
            let skip: Vec<String> = names.iter().map(|name| Self::key(name)).collect();
            self.in_flight.borrow().iter().filter(|(key, _)| !skip.contains(key)).map(|(_, count)| *count).sum()
        }

        fn take_persistence_errors(&self) -> Vec<String> {
            self.errors.drain()
        }

        fn take_failed_writes(&self) -> Vec<String> {
            self.errors.take_failed_writes()
        }

        fn write_failed(&self, name: &str) -> bool {
            self.errors.unsynced(&Self::key(name)).is_some()
        }

        fn failed_write_base(&self, name: &str) -> Option<String> {
            self.errors.unsynced(&Self::key(name))
        }

        fn browser_location(&self) -> String {
            // The RAW navigable path (breadcrumb / back-forward / path-edit rely on
            // this being feed-able straight back to `browser_navigate`); the human
            // "virtual filesystem" context lives in `backend_label`.
            self.browser_dir.borrow().clone()
        }

        fn browser_entries(&self, extensions: &[&str]) -> Vec<BrowserEntry> {
            let key = {
                let entries = self.entries.borrow();
                ListingKey {
                    dir: self.browser_dir.borrow().clone(),
                    extensions: extensions.iter().map(|e| e.to_string()).collect(),
                    mutations: self.mutations.get(),
                    keys: entries.len(),
                    bytes: entries.values().map(Entry::len).sum(),
                }
            };
            if let Some((cached, listing)) = self.listing.borrow().as_ref() {
                if *cached == key {
                    return listing.clone();
                }
            }
            let listing = self.list_folder(extensions);
            *self.listing.borrow_mut() = Some((key, listing.clone()));
            listing
        }


        fn browser_enter(&self, identity: &str) -> Result<(), String> {
            if identity == "/models" || identity.starts_with("/models/") {
                *self.browser_dir.borrow_mut() = identity.trim_end_matches('/').to_string();
                Ok(())
            } else {
                Err("the browser virtual filesystem is rooted at /models".into())
            }
        }

        fn browser_up(&self) -> Result<(), String> {
            let current = self.browser_dir.borrow().clone();
            if current == "/" {
                return Ok(());
            }
            let parent = current
                .rsplit_once('/')
                .map(|(parent, _)| parent)
                .unwrap_or("");
            *self.browser_dir.borrow_mut() = if parent.is_empty() {
                "/".into()
            } else {
                parent.into()
            };
            Ok(())
        }

        fn browser_home(&self) -> Result<(), String> {
            *self.browser_dir.borrow_mut() = "/models".into();
            Ok(())
        }

        fn browser_root(&self) -> Result<(), String> {
            *self.browser_dir.borrow_mut() = "/".into();
            Ok(())
        }

        fn browser_navigate(&self, location: &str) -> Result<(), String> {
            let loc = location.trim_end_matches('/');
            let loc = if loc.is_empty() { "/" } else { loc };
            if loc == "/" || loc == "/models" || loc.starts_with("/models/") {
                *self.browser_dir.borrow_mut() = loc.to_string();
                Ok(())
            } else {
                Err("the browser virtual filesystem is rooted at /models".into())
            }
        }

        fn browser_places(&self) -> Vec<BrowserPlace> {
            vec![
                BrowserPlace {
                    label: "Models".into(),
                    location: "/models".into(),
                    kind: PlaceKind::Models,
                },
                BrowserPlace {
                    label: "/".into(),
                    location: "/".into(),
                    kind: PlaceKind::Root,
                },
            ]
        }

        fn browser_create_dir(&self, name: &str) -> Result<(), String> {
            if name.is_empty()
                || name == "."
                || name == ".."
                || name.contains('/')
                || name.contains('\\')
            {
                return Err("folder name must be one path component".into());
            }
            let current = self.browser_dir.borrow().clone();
            if !current.starts_with("/models") {
                return Err("folders can only be created under /models".into());
            }
            let relative = Self::child_path(&current, name)
                .trim_start_matches("/models/")
                .to_string();
            // A folder is a zero-length marker key; the explorer derives the tree
            // from the key prefixes alone.
            let key = format!("{DIR_PREFIX}{relative}/");
            self.entries
                .borrow_mut()
                .insert(key.clone(), Entry::Resident(String::new()));
            let backend = self.backend.clone();
            let put_key = key.clone();
            self.push(name, &key, move || backend.put(&put_key, ""));
            Ok(())
        }

        fn browser_write(&self, name: &str, contents: &str) -> Result<String, String> {
            let file = model_display_name(name);
            if file.is_empty() {
                return Err("invalid file name".into());
            }
            let current = self.browser_dir.borrow().clone();
            if !current.starts_with("/models") {
                return Err("select a folder under /models".into());
            }
            let identity = Self::child_path(&current, &super::model_file_name(&file));
            self.write(&identity, contents)?;
            Ok(identity)
        }
    }
}

#[cfg(target_arch = "wasm32")]
#[path = "store_host.rs"]
mod host;

// --- Browser: IndexedDB documents + download / upload interchange --------------
#[cfg(target_arch = "wasm32")]
mod web_model {
    use super::mirror_store::{
        BackendFuture, MirrorStore, StoreBackend, UnavailableBackend, DIR_PREFIX, FILE_PREFIX, PREFIX,
    };
    use super::{
        model_display_name, BrowserEntry, BrowserPlace, ImportedFile, ModelStore,
    };
    use std::cell::RefCell;
    use std::future::Future;
    use std::pin::Pin;
    use std::rc::Rc;
    use std::task::{Context, Poll, Waker};
    use wasm_bindgen::prelude::*;
    use wasm_bindgen::JsCast;

    // The origin-private persistent store on the web is **IndexedDB**. It replaced
    // `localStorage`, whose ~5-10 MB per-origin quota cannot hold a single native
    // BREP payload (a measured STEP import: ~35 MB), and it is the only browser
    // store that is both large and enumerable without a permission gesture (unlike
    // the File System Access API, which fails headless). Its API is ASYNC, hence
    // the mirror in [`mirror_store`](super::mirror_store); the key scheme is the
    // localStorage one, byte for byte. **Download + upload** below still bridge to
    // the user's REAL filesystem for portability.
    const DB_NAME: &str = "brep-app";
    const DB_VERSION: u32 = 1;
    /// The single key/value object store; keys are the `brep-app:*` strings.
    const STORE_NAME: &str = "kv";
    /// The cross-tab change channel. IndexedDB is shared by every tab of the
    /// origin but says NOTHING when another connection writes it, so each tab's
    /// hydrated mirror would sit at its boot-time contents until reloaded — save a
    /// part in one tab, and the tab holding the assembly cannot insert it. Every
    /// tab posts the key it just committed here and re-reads the keys it is told
    /// about; a [`BroadcastChannel`](web_sys::BroadcastChannel) never echoes to
    /// the object that sent the message, so a tab hears only the others.
    const CHANNEL_NAME: &str = "brep-app:store";

    thread_local! {
        /// The single hidden `<input type=file>`, created once and reused.
        static IMPORT_INPUT: RefCell<Option<web_sys::HtmlInputElement>> = const { RefCell::new(None) };
        /// The most recent completed upload, awaiting the panel's poll.
        static IMPORTED: RefCell<Option<ImportedFile>> = const { RefCell::new(None) };
        /// The file chooser's own input and slot ([`ModelStore::begin_pick_file`]):
        /// a picked attachment must never be taken by the model-import lane.
        static PICK_INPUT: RefCell<Option<web_sys::HtmlInputElement>> = const { RefCell::new(None) };
        static PICKED: RefCell<Option<ImportedFile>> = const { RefCell::new(None) };
        /// The egui context, so an ASYNC callback (a `FileReader` load, a failed
        /// IndexedDB write) can wake the reactive eframe loop (the app only
        /// repaints on input events + explicit requests). Without it a completed
        /// upload — or a "your model did not save" notice — sits unshown until the
        /// user happens to move the mouse. Seeded once at boot via [`set_repaint_ctx`].
        static REPAINT_CTX: RefCell<Option<eframe::egui::Context>> = const { RefCell::new(None) };
        /// The store built by [`hydrate`] inside the async wasm entry point,
        /// waiting for `BrepApp::new` to pick it up through
        /// [`default_model_store`](super::default_model_store). The hand-off is a
        /// thread-local rather than a closure capture so the app constructor keeps
        /// its platform-free signature.
        static BOOT_STORE: RefCell<Option<IdbModelStore>> = const { RefCell::new(None) };
        /// Why a page the PLM serves is on IndexedDB instead (the PLM refused
        /// its session), shown once on the first frame.
        static BOOT_NOTICE: RefCell<Option<String>> = const { RefCell::new(None) };
        /// The same reason, kept for the PLM tab after the notice is drained.
        static BOOT_REASON: RefCell<Option<String>> = const { RefCell::new(None) };
    }

    fn set_boot_notice(notice: String) {
        BOOT_REASON.with(|r| *r.borrow_mut() = Some(notice.clone()));
        BOOT_NOTICE.with(|n| *n.borrow_mut() = Some(format!("{notice} — this page uses the browser's storage")));
    }

    /// Register the egui context used to wake the frame loop when an async browser
    /// upload — or a write-behind persistence failure — completes. Called once from
    /// the app shell at construction.
    pub fn set_repaint_ctx(ctx: eframe::egui::Context) {
        REPAINT_CTX.with(|c| *c.borrow_mut() = Some(ctx));
    }

    /// Ask the reactive frame loop for a repaint. Reads `REPAINT_CTX` at CALL time,
    /// so it does not matter that the store is built (during boot) before the app
    /// shell registers the context.
    /// A task that asks for a frame after every poll; see [`super::spawn_waking`].
    pub(crate) struct WakeOnPoll(pub(crate) std::pin::Pin<Box<dyn Future<Output = ()>>>);

    impl Future for WakeOnPoll {
        type Output = ();
        fn poll(mut self: std::pin::Pin<&mut Self>, cx: &mut std::task::Context<'_>) -> std::task::Poll<()> {
            let poll = self.0.as_mut().poll(cx);
            wake_frame_loop();
            poll
        }
    }

    pub(crate) fn wake_frame_loop() {
        REPAINT_CTX.with(|c| {
            if let Some(ctx) = c.borrow().as_ref() {
                ctx.request_repaint();
            }
        });
    }

    // --- IndexedDB request/transaction -> Future ----------------------------------
    // Hand-rolled rather than pulling `indexed_db_futures`: this crate deliberately
    // keeps its wasm dependency tree thin (the HTTP client, src/net.rs, is hand-rolled
    // over `fetch` for the same reason), and the whole adapter is the ~60 lines
    // below. It owns its `Closure`s — dropping the future clears the handlers — so
    // a session of saves does not leak a pair of JS closures per write, which a
    // `Closure::forget()` sketch would.

    #[derive(Default)]
    struct Settled {
        outcome: Option<Result<JsValue, String>>,
        waker: Option<Waker>,
    }

    /// Which DOM event pair the future is listening to. Kept so `Drop` can detach
    /// the handlers (and with them the Rust closures' reference back to the target).
    enum EventSource {
        Request(web_sys::IdbRequest),
        Transaction(web_sys::IdbTransaction),
    }

    /// One IndexedDB completion, as a `Future`.
    struct IdbFuture {
        source: EventSource,
        settled: Rc<RefCell<Settled>>,
        /// Owned so the closures live exactly as long as the future.
        _handlers: Vec<Closure<dyn FnMut(web_sys::Event)>>,
    }

    fn settle(settled: &Rc<RefCell<Settled>>, outcome: Result<JsValue, String>) {
        let waker = {
            let mut settled = settled.borrow_mut();
            if settled.outcome.is_none() {
                settled.outcome = Some(outcome);
            }
            settled.waker.take()
        };
        if let Some(waker) = waker {
            waker.wake();
        }
    }

    fn request_error(request: &web_sys::IdbRequest) -> String {
        request
            .error()
            .ok()
            .flatten()
            .map(|error| format!("{}: {}", error.name(), error.message()))
            .unwrap_or_else(|| "IndexedDB request failed".into())
    }

    fn js_error(value: &JsValue) -> String {
        value
            .as_string()
            .or_else(|| js_sys::Reflect::get(value, &JsValue::from_str("message")).ok()?.as_string())
            .unwrap_or_else(|| format!("{value:?}"))
    }

    /// Resolve when `request` succeeds, with its `result`.
    fn on_request(request: web_sys::IdbRequest) -> IdbFuture {
        let settled = Rc::new(RefCell::new(Settled::default()));
        let success = {
            let settled = settled.clone();
            let request = request.clone();
            Closure::wrap(Box::new(move |_event: web_sys::Event| {
                let value = request.result().unwrap_or(JsValue::UNDEFINED);
                settle(&settled, Ok(value));
            }) as Box<dyn FnMut(web_sys::Event)>)
        };
        let failure = {
            let settled = settled.clone();
            let request = request.clone();
            Closure::wrap(Box::new(move |_event: web_sys::Event| {
                settle(&settled, Err(request_error(&request)));
            }) as Box<dyn FnMut(web_sys::Event)>)
        };
        request.set_onsuccess(Some(success.as_ref().unchecked_ref()));
        request.set_onerror(Some(failure.as_ref().unchecked_ref()));
        IdbFuture {
            source: EventSource::Request(request),
            settled,
            _handlers: vec![success, failure],
        }
    }

    /// Resolve when `transaction` COMMITS.
    ///
    /// A write must be awaited here, not on the `put` request's `onsuccess`: the
    /// request succeeds before the transaction commits, and a page reload can abort
    /// an uncommitted `readwrite` transaction. For a multi-megabyte payload that
    /// window is real, and "the save is durable" is exactly the claim the pending
    /// counter and the reload test rest on.
    fn on_transaction(transaction: web_sys::IdbTransaction) -> IdbFuture {
        let settled = Rc::new(RefCell::new(Settled::default()));
        let complete = {
            let settled = settled.clone();
            Closure::wrap(Box::new(move |_event: web_sys::Event| {
                settle(&settled, Ok(JsValue::UNDEFINED));
            }) as Box<dyn FnMut(web_sys::Event)>)
        };
        let describe = {
            let transaction = transaction.clone();
            move |fallback: &str| {
                transaction
                    .error()
                    .map(|error| format!("{}: {}", error.name(), error.message()))
                    .unwrap_or_else(|| fallback.to_string())
            }
        };
        let failure = {
            let settled = settled.clone();
            let describe = describe.clone();
            Closure::wrap(Box::new(move |_event: web_sys::Event| {
                settle(&settled, Err(describe("IndexedDB transaction failed")));
            }) as Box<dyn FnMut(web_sys::Event)>)
        };
        let abort = {
            let settled = settled.clone();
            Closure::wrap(Box::new(move |_event: web_sys::Event| {
                settle(
                    &settled,
                    Err(describe("IndexedDB transaction aborted (quota?)")),
                );
            }) as Box<dyn FnMut(web_sys::Event)>)
        };
        transaction.set_oncomplete(Some(complete.as_ref().unchecked_ref()));
        transaction.set_onerror(Some(failure.as_ref().unchecked_ref()));
        transaction.set_onabort(Some(abort.as_ref().unchecked_ref()));
        IdbFuture {
            source: EventSource::Transaction(transaction),
            settled,
            _handlers: vec![complete, failure, abort],
        }
    }

    impl Future for IdbFuture {
        type Output = Result<JsValue, String>;

        fn poll(self: Pin<&mut Self>, cx: &mut Context<'_>) -> Poll<Self::Output> {
            let mut settled = self.settled.borrow_mut();
            if let Some(outcome) = settled.outcome.take() {
                return Poll::Ready(outcome);
            }
            settled.waker = Some(cx.waker().clone());
            Poll::Pending
        }
    }

    impl Drop for IdbFuture {
        fn drop(&mut self) {
            // Detach the handlers, breaking the target -> closure -> target cycle
            // so the closures we own are actually freed.
            match &self.source {
                EventSource::Request(request) => {
                    request.set_onsuccess(None);
                    request.set_onerror(None);
                }
                EventSource::Transaction(transaction) => {
                    transaction.set_oncomplete(None);
                    transaction.set_onerror(None);
                    transaction.set_onabort(None);
                }
            }
        }
    }

    // --- the IndexedDB backend -----------------------------------------------------

    /// [`StoreBackend`] over one IndexedDB object store. The ONLY place in the
    /// crate that knows what IndexedDB is.
    pub(super) struct IdbBackend {
        db: web_sys::IdbDatabase,
        /// The cross-tab notification channel (see [`CHANNEL_NAME`]), or `None`
        /// where the browser does not offer one — then this tab still saves and
        /// still reads, it just will not hear about another tab's saves.
        channel: Option<web_sys::BroadcastChannel>,
    }

    impl IdbBackend {
        /// Open (creating on first use) the application database. `Err` on any
        /// browser that blocks storage — private windows, "block all cookies"
        /// setups — which the caller turns into a loud, non-persisting session.
        ///
        /// `channel` is the tab's ONE [`BroadcastChannel`](web_sys::BroadcastChannel)
        /// handle, shared with [`hydrate`]'s listener: posting and listening on the
        /// same object is what keeps a tab from hearing its own writes back (the
        /// channel never delivers a message to the object that sent it).
        async fn open(channel: Option<web_sys::BroadcastChannel>) -> Result<Self, String> {
            let factory = web_sys::window()
                .ok_or("no window")?
                .indexed_db()
                .map_err(|e| js_error(&e))?
                .ok_or("no indexedDB on this window")?;
            let request = factory
                .open_with_u32(DB_NAME, DB_VERSION)
                .map_err(|e| js_error(&e))?;

            // Create the object store on first open / version bump. The request is
            // captured directly (rather than read off the event target) so no
            // `EventTarget` binding is needed.
            let upgrading = request.clone();
            let upgrade = Closure::wrap(Box::new(move |_event: web_sys::Event| {
                if let Ok(value) = upgrading.result() {
                    if let Ok(db) = value.dyn_into::<web_sys::IdbDatabase>() {
                        // Errors here mean the store already exists — harmless.
                        let _ = db.create_object_store(STORE_NAME);
                    }
                }
            }) as Box<dyn FnMut(web_sys::Event)>);
            request.set_onupgradeneeded(Some(upgrade.as_ref().unchecked_ref()));

            let opened = on_request(request.clone().unchecked_into::<web_sys::IdbRequest>()).await;
            request.set_onupgradeneeded(None);
            drop(upgrade);

            let db = opened?
                .dyn_into::<web_sys::IdbDatabase>()
                .map_err(|_| "IndexedDB open returned no database".to_string())?;
            Ok(Self { db, channel })
        }

        /// Tell the other tabs of this origin that `key` changed, so their mirrors
        /// can re-read it. Only the FILESYSTEM key space is announced: `@settings`,
        /// `@dock_layout`, `@recovery` and friends are per-tab working state, and
        /// syncing them live would have two windows fight over one layout.
        fn announce(channel: &Option<web_sys::BroadcastChannel>, key: &str) {
            if !key.starts_with(PREFIX) && !key.starts_with(DIR_PREFIX) && !key.starts_with(FILE_PREFIX) {
                return;
            }
            if let Some(channel) = channel {
                // A failed post costs this tab nothing it can act on — the write
                // itself landed — so it is dropped rather than toasted.
                let _ = channel.post_message(&JsValue::from_str(key));
            }
        }

        /// Start a transaction and reach its object store. The transaction handle
        /// is returned so a write can await its COMMIT.
        fn transact(
            &self,
            mode: web_sys::IdbTransactionMode,
        ) -> Result<(web_sys::IdbTransaction, web_sys::IdbObjectStore), String> {
            let transaction = self
                .db
                .transaction_with_str_and_mode(STORE_NAME, mode)
                .map_err(|e| js_error(&e))?;
            let store = transaction.object_store(STORE_NAME).map_err(|e| js_error(&e))?;
            Ok((transaction, store))
        }
    }

    impl StoreBackend for IdbBackend {
        fn label(&self) -> String {
            "browser storage (IndexedDB) · download/upload for files".into()
        }

        /// IndexedDB commits `readwrite` transactions in creation order, and
        /// `put` / `delete` create theirs synchronously — so the mirror issues
        /// every write at once, exactly as it did before the send queue existed.
        fn orders_writes_per_key(&self) -> bool {
            true
        }

        fn load_all(&self) -> BackendFuture<Vec<(String, String)>> {
            // Two whole-store requests in ONE readonly transaction rather than a
            // cursor: `getAllKeys` and `getAll` both come back in key order, so
            // zipping them reconstructs the key space in one round trip each.
            let started = (|| -> Result<(IdbFuture, IdbFuture), String> {
                let (_transaction, store) = self.transact(web_sys::IdbTransactionMode::Readonly)?;
                let keys = store.get_all_keys().map_err(|e| js_error(&e))?;
                let values = store.get_all().map_err(|e| js_error(&e))?;
                Ok((on_request(keys), on_request(values)))
            })();
            Box::pin(async move {
                let (keys, values) = started?;
                let keys = js_sys::Array::from(&keys.await?);
                let values = js_sys::Array::from(&values.await?);
                if keys.length() != values.length() {
                    return Err("IndexedDB returned mismatched keys and values".into());
                }
                let mut entries = Vec::with_capacity(keys.length() as usize);
                for i in 0..keys.length() {
                    let (Some(key), Some(value)) =
                        (keys.get(i).as_string(), values.get(i).as_string())
                    else {
                        // A non-string entry is not ours; skipping it is safer than
                        // failing the whole hydrate.
                        continue;
                    };
                    entries.push((key, value));
                }
                Ok(entries)
            })
        }

        #[cfg(feature = "automation")]
        fn move_files(&self, entries: Vec<(String, String, String)>) -> BackendFuture<()> {
            let started = (|| -> Result<IdbFuture, String> {
                let (transaction, store) = self.transact(web_sys::IdbTransactionMode::Readwrite)?;
                for (old, new, value) in &entries {
                    let put = store.put_with_key(&JsValue::from_str(value), &JsValue::from_str(new));
                    let delete = put.and_then(|_| store.delete(&JsValue::from_str(old)));
                    if let Err(error) = delete {
                        let _ = transaction.abort();
                        return Err(js_error(&error));
                    }
                }
                Ok(on_transaction(transaction))
            })();
            let channel = self.channel.clone();
            Box::pin(async move {
                started?.await?;
                for (old, new, _) in entries {
                    Self::announce(&channel, &old);
                    Self::announce(&channel, &new);
                }
                Ok(())
            })
        }

        fn get(&self, key: &str) -> BackendFuture<Option<String>> {
            let started = (|| -> Result<IdbFuture, String> {
                let (_transaction, store) = self.transact(web_sys::IdbTransactionMode::Readonly)?;
                let request = store.get(&JsValue::from_str(key)).map_err(|e| js_error(&e))?;
                Ok(on_request(request))
            })();
            Box::pin(async move {
                // An absent key resolves to `undefined`, which is the `None` the
                // mirror turns into a removal.
                Ok(started?.await?.as_string())
            })
        }

        fn put(&self, key: &str, value: &str) -> BackendFuture<()> {
            // The transaction is created and the request issued SYNCHRONOUSLY, so
            // two writes of the same key commit in call order (IndexedDB commits
            // `readwrite` transactions in creation order) no matter how the futures
            // are later polled — the per-key FIFO obligation in `StoreBackend`.
            let started = (|| -> Result<IdbFuture, String> {
                let (transaction, store) =
                    self.transact(web_sys::IdbTransactionMode::Readwrite)?;
                store
                    .put_with_key(&JsValue::from_str(value), &JsValue::from_str(key))
                    .map_err(|e| js_error(&e))?;
                Ok(on_transaction(transaction))
            })();
            let channel = self.channel.clone();
            let key = key.to_string();
            Box::pin(async move {
                started?.await?;
                // AFTER the commit, never before: a tab told about the key reads
                // it back immediately, and must not be able to read the old bytes.
                Self::announce(&channel, &key);
                Ok(())
            })
        }

        fn delete(&self, key: &str) -> BackendFuture<()> {
            let started = (|| -> Result<IdbFuture, String> {
                let (transaction, store) =
                    self.transact(web_sys::IdbTransactionMode::Readwrite)?;
                store
                    .delete(&JsValue::from_str(key))
                    .map_err(|e| js_error(&e))?;
                Ok(on_transaction(transaction))
            })();
            let channel = self.channel.clone();
            let key = key.to_string();
            Box::pin(async move {
                started?.await?;
                Self::announce(&channel, &key);
                Ok(())
            })
        }
    }

    // --- boot ----------------------------------------------------------------------

    /// Bring up browser persistence and hydrate the whole key space into memory.
    ///
    /// Called from the async wasm entry point BEFORE `eframe::WebRunner::start`, so
    /// by the time any synchronous [`ModelStore::read`] can run, the mirror is
    /// complete — that ordering is the entire reason the trait stays synchronous.
    ///
    /// On failure there is NO quiet fallback: the session gets an
    /// [`UnavailableBackend`], which keeps the app usable in memory while saying so
    /// in the panel header and toasting every write that does not persist.
    pub(super) async fn hydrate() {
        let wake: Rc<dyn Fn()> = Rc::new(wake_frame_loop);
        if super::host::available() {
            let backend: Rc<dyn StoreBackend> = Rc::new(super::host::HostBackend);
            let core = match backend.load_index().await {
                Ok(entries) => MirrorStore::from_index(backend, entries, Some(wake)),
                Err(error) => unavailable(format!("OrcaSlicer storage: {error}"), Some(wake)),
            };
            install_verification_hooks(&core);
            BOOT_STORE.with(|c| *c.borrow_mut() = Some(IdbModelStore { core }));
            return;
        }
        let channel = web_sys::BroadcastChannel::new(CHANNEL_NAME).ok();
        let core = match IdbBackend::open(channel.clone()).await {
            Ok(backend) => {
                let mut backend: Rc<dyn StoreBackend> = Rc::new(backend);
                // A page the PLM serves (D6, `/cad/app/`) keeps its documents
                // and preferences there, with `@recovery` in IndexedDB first.
                // A refusal keeps the page on IndexedDB and says why; a page
                // served from anywhere else never asks.
                match crate::plm::backend::open_web_session(backend.clone()).await {
                    Ok(Some(plm)) => backend = plm,
                    Ok(None) => {}
                    Err(sentence) => set_boot_notice(format!("PLM: {sentence}")),
                }
                // `load_index`'s default IS `load_all` with every value
                // resident, so a browser origin still hydrates whole; the
                // index-only PLM keeps document bodies unloaded until an actual
                // read. Never prefetch the catalog: its bodies can exceed WASM memory.
                match backend.load_index().await {
                    Ok(entries) => {
                        let core = MirrorStore::from_index(backend, entries, Some(wake));
                        // Hydration is the LAST all-at-once read. From here the
                        // mirror keeps up with the other tabs one key at a time,
                        // so a part saved next door is insertable here without a
                        // reload.
                        listen_for_other_tabs(&core, channel);
                        core
                    }
                    // The database opened but would not read. Writing against a
                    // half-known key space could overwrite documents the mirror
                    // never saw, so treat it as unavailable rather than risk that.
                    Err(message) => unavailable(
                        format!("IndexedDB could not be read ({message})"),
                        Some(wake),
                    ),
                }
            }
            Err(message) => unavailable(format!("IndexedDB unavailable ({message})"), Some(wake)),
        };
        install_verification_hooks(&core);
        BOOT_STORE.with(|c| *c.borrow_mut() = Some(IdbModelStore { core }));
    }

    /// Subscribe this tab's mirror to the other tabs' commits: each message is a
    /// key one of them just wrote, and the mirror re-reads exactly that key.
    ///
    /// The handler is `forget()`-ed — one per tab, alive for the session, the same
    /// pattern the verification hooks use. It holds a `MirrorStore` clone, which is
    /// another handle on the SAME session state, not a copy of it.
    fn listen_for_other_tabs(core: &MirrorStore, channel: Option<web_sys::BroadcastChannel>) {
        let Some(channel) = channel else {
            return;
        };
        let core = core.clone();
        let on_message = Closure::wrap(Box::new(move |event: web_sys::MessageEvent| {
            if let Some(key) = event.data().as_string() {
                core.refresh_key(key);
            }
        }) as Box<dyn FnMut(web_sys::MessageEvent)>);
        channel.set_onmessage(Some(on_message.as_ref().unchecked_ref()));
        on_message.forget();
        // The channel object itself must outlive this call — a dropped
        // `BroadcastChannel` stops delivering — and it does: `IdbBackend` holds the
        // same handle for the life of the session.
    }

    /// A session with no persistence: empty, in-memory, and loud about it.
    fn unavailable(reason: String, wake: Option<Rc<dyn Fn()>>) -> MirrorStore {
        let core = MirrorStore::new(
            Rc::new(UnavailableBackend::new(reason.clone())),
            Vec::new(),
            wake,
        );
        // Seed the notice channel so the FIRST frame tells the user, before they
        // have saved anything and discovered it the hard way.
        core.report(if super::host::available() {
            format!("{reason} — this session will not be saved; check OrcaSlicer plugin permissions and reload")
        } else {
            format!("{reason} — this session will not be saved; use Download to keep your work")
        });
        core
    }

    /// Hand the hydrated store to `BrepApp::new`. If boot never ran (no code path
    /// does that today), the app still starts — non-persisting and saying so.
    pub(super) fn take_boot_store() -> Box<dyn ModelStore> {
        let store = BOOT_STORE.with(|c| c.borrow_mut().take()).unwrap_or_else(|| {
            let wake: Rc<dyn Fn()> = Rc::new(wake_frame_loop);
            IdbModelStore {
                core: unavailable("storage was never initialised".into(), Some(wake)),
            }
        });
        Box::new(store)
    }

    // --- verification hooks ---------------------------------------------------------

    /// Publish `window.__brepStore*` handles onto the LIVE store, in the same
    /// spirit as the app shell's `__brep*` state globals: the headed verifier needs
    /// to write a payload far larger than any UI gesture can type, then prove it
    /// survived a reload. `__brepStorePending` is what makes that check non-racy —
    /// it reaches zero only once the backing transaction has COMMITTED.
    /// `__brepStoreRead` is the read side of the same seam: a script that saves
    /// through the UI has to be able to look at what landed.
    fn install_verification_hooks(core: &MirrorStore) {
        let Some(window) = web_sys::window() else {
            return;
        };
        let publish = |name: &str, value: &JsValue| {
            let _ = js_sys::Reflect::set(&window, &JsValue::from_str(name), value);
        };

        let store = core.clone();
        let write = Closure::wrap(Box::new(move |name: String, contents: String| -> JsValue {
            match store.write(&name, &contents) {
                Ok(()) => JsValue::NULL,
                Err(message) => JsValue::from_str(&message),
            }
        }) as Box<dyn FnMut(String, String) -> JsValue>);
        publish("__brepStoreWrite", write.as_ref());
        write.forget();

        let store = core.clone();
        let len = Closure::wrap(Box::new(move |name: String| -> f64 {
            store.len_of(&name).map(|n| n as f64).unwrap_or(-1.0)
        }) as Box<dyn FnMut(String) -> f64>);
        publish("__brepStoreLen", len.as_ref());
        len.forget();

        // The READ sibling of `__brepStoreWrite`. Without it a headed script can
        // only prove a save happened, not WHAT was saved: the assemblies sweep
        // used to read the document straight out of `localStorage`, which the
        // IndexedDB migration silently emptied.
        let store = core.clone();
        let read = Closure::wrap(Box::new(move |name: String| -> JsValue {
            match store.read(&name) {
                Some(contents) => JsValue::from_str(&contents),
                None => JsValue::NULL,
            }
        }) as Box<dyn FnMut(String) -> JsValue>);
        publish("__brepStoreRead", read.as_ref());
        read.forget();

        let store = core.clone();
        let list = Closure::wrap(Box::new(move || -> JsValue {
            JsValue::from_str(&serde_json::to_string(&store.list()).unwrap_or_default())
        }) as Box<dyn FnMut() -> JsValue>);
        publish("__brepStoreList", list.as_ref());
        list.forget();

        let store = core.clone();
        let errors = Closure::wrap(Box::new(move || -> JsValue {
            JsValue::from_str(&serde_json::to_string(&store.error_history()).unwrap_or_default())
        }) as Box<dyn FnMut() -> JsValue>);
        publish("__brepStoreErrors", errors.as_ref());
        errors.forget();

        // The DELETE sibling of `__brepStoreWrite`, so the two-tab check in
        // `web/verify_store.mjs` can prove the second half of live storage: a
        // document removed in one tab leaves the other tab's list as well.
        let store = core.clone();
        let remove = Closure::wrap(Box::new(move |name: String| -> JsValue {
            match store.remove(&name) {
                Ok(()) => JsValue::NULL,
                Err(message) => JsValue::from_str(&message),
            }
        }) as Box<dyn FnMut(String) -> JsValue>);
        publish("__brepStoreRemove", remove.as_ref());
        remove.forget();

        let store = core.clone();
        let pending = Closure::wrap(Box::new(move || -> f64 { store.pending() as f64 })
            as Box<dyn FnMut() -> f64>);
        publish("__brepStorePending", pending.as_ref());
        pending.forget();
    }

    // --- real-file interchange (download / upload) ----------------------------------
    // Free functions, not methods: they are pure browser plumbing with no store
    // state, and keeping them out of the store type leaves `IdbModelStore` as a
    // thin seam between the mirror and this lane.

    /// Lazily create the reusable hidden file input, wiring its `change` handler
    /// (which reads the chosen file and stashes it for `take_import`). `accept` is
    /// (re)applied every call so the picker's filter matches the current lane (the
    /// `.nbrep` model lane vs. a `.step` import lane).
    /// The file chooser's hidden input, created once: any file, its own name
    /// kept whole, its bytes into [`PICKED`].
    fn pick_input() -> Option<web_sys::HtmlInputElement> {
        if let Some(existing) = PICK_INPUT.with(|c| c.borrow().clone()) {
            return Some(existing);
        }
        let document = web_sys::window()?.document()?;
        let input: web_sys::HtmlInputElement = document.create_element("input").ok()?.dyn_into().ok()?;
        input.set_type("file");
        input.set_hidden(true);
        let input_for_cb = input.clone();
        let onchange = Closure::wrap(Box::new(move |_e: web_sys::Event| {
            let Some(file) = input_for_cb.files().and_then(|files| files.get(0)) else { return };
            let name = file.name();
            let Ok(reader) = web_sys::FileReader::new() else { return };
            let reader_for_load = reader.clone();
            let onload = Closure::wrap(Box::new(move |_e: web_sys::Event| {
                if let Ok(value) = reader_for_load.result() {
                    let bytes = js_sys::Uint8Array::new(&value).to_vec();
                    PICKED.with(|c| *c.borrow_mut() = Some(ImportedFile { name: name.clone(), bytes }));
                    wake_frame_loop();
                }
            }) as Box<dyn FnMut(web_sys::Event)>);
            reader.set_onload(Some(onload.as_ref().unchecked_ref()));
            onload.forget();
            let _ = reader.read_as_array_buffer(&file);
        }) as Box<dyn FnMut(web_sys::Event)>);
        input.set_onchange(Some(onchange.as_ref().unchecked_ref()));
        onchange.forget();
        if let Some(body) = document.body() {
            let _ = body.append_child(&input);
        }
        PICK_INPUT.with(|c| *c.borrow_mut() = Some(input.clone()));
        Some(input)
    }

    fn ensure_input(accept: &str) -> Option<web_sys::HtmlInputElement> {
        if let Some(existing) = IMPORT_INPUT.with(|c| c.borrow().clone()) {
            existing.set_accept(accept);
            return Some(existing);
        }
        let document = web_sys::window()?.document()?;
        let input: web_sys::HtmlInputElement =
            document.create_element("input").ok()?.dyn_into().ok()?;
        input.set_type("file");
        input.set_accept(accept);
        input.set_hidden(true);

        // Read bytes so binary STL is not corrupted at the browser boundary.
        let input_for_cb = input.clone();
        let onchange = Closure::wrap(Box::new(move |_e: web_sys::Event| {
            let Some(files) = input_for_cb.files() else { return };
            let Some(file) = files.get(0) else { return };
            let name = file.name();
            let Ok(reader) = web_sys::FileReader::new() else { return };
            let reader_for_load = reader.clone();
            let onload = Closure::wrap(Box::new(move |_e: web_sys::Event| {
                if let Ok(value) = reader_for_load.result() {
                    let bytes = js_sys::Uint8Array::new(&value).to_vec();
                    IMPORTED.with(|c| *c.borrow_mut() = Some(ImportedFile {
                        name: model_display_name(&name),
                        bytes,
                    }));
                    // Wake the reactive frame loop so the file panel polls
                    // `take_import` THIS frame, not on the next stray input event.
                    wake_frame_loop();
                }
            }) as Box<dyn FnMut(web_sys::Event)>);
            reader.set_onload(Some(onload.as_ref().unchecked_ref()));
            // One small per-import leak (the app runs for the page lifetime).
            onload.forget();
            let _ = reader.read_as_array_buffer(&file);
        }) as Box<dyn FnMut(web_sys::Event)>);
        input.set_onchange(Some(onchange.as_ref().unchecked_ref()));
        onchange.forget(); // created once — leak is bounded

        if let Some(body) = document.body() {
            let _ = body.append_child(&input);
        }
        IMPORT_INPUT.with(|c| *c.borrow_mut() = Some(input.clone()));
        Some(input)
    }

    /// Offer `contents` to the user as a download named EXACTLY `file_name`, via a
    /// Blob object-URL + a synthetic anchor click.
    fn download(file_name: &str, mime: &str, contents: &str) -> Result<(), String> {
        let parts = js_sys::Array::of1(&JsValue::from_str(contents));
        let options = web_sys::BlobPropertyBag::new();
        options.set_type(mime);
        let blob = web_sys::Blob::new_with_str_sequence_and_options(&parts, &options)
            .map_err(|_| "blob create failed".to_string())?;
        click_download(file_name, &blob)
    }

    /// [`download`] for BINARY content: the bytes are handed to the Blob as a
    /// `Uint8Array`, so nothing on the way out reinterprets them as UTF-8.
    pub(crate) fn download_bytes(file_name: &str, mime: &str, contents: &[u8]) -> Result<(), String> {
        let array = js_sys::Uint8Array::new_with_length(contents.len() as u32);
        array.copy_from(contents);
        let parts = js_sys::Array::of1(&array);
        let options = web_sys::BlobPropertyBag::new();
        options.set_type(mime);
        let blob = web_sys::Blob::new_with_u8_array_sequence_and_options(&parts, &options)
            .map_err(|_| "blob create failed".to_string())?;
        click_download(file_name, &blob)
    }

    /// The half both downloads share: an object URL for `blob`, a synthetic
    /// anchor click carrying EXACTLY `file_name`, then the URL released.
    fn click_download(file_name: &str, blob: &web_sys::Blob) -> Result<(), String> {
        if super::host::available() {
            let name = file_name.to_owned();
            let blob = blob.clone();
            wasm_bindgen_futures::spawn_local(async move {
                let result = async {
                    let buffer = wasm_bindgen_futures::JsFuture::from(blob.array_buffer()).await
                        .map_err(|e| format!("export bytes: {e:?}"))?;
                    let bytes = js_sys::Uint8Array::new(&buffer).to_vec();
                    let binary: String = bytes.into_iter().map(char::from).collect();
                    let encoded = web_sys::window().ok_or("no window")?.btoa(&binary)
                        .map_err(|e| format!("export encoding: {e:?}"))?;
                    super::host::request(serde_json::json!({"op":"export", "name":name,
                        "base64":encoded})).await
                }.await;
                if let Err(error) = result {
                    BOOT_NOTICE.with(|n| *n.borrow_mut() = Some(format!("Local export failed: {error}")));
                    wake_frame_loop();
                }
            });
            return Ok(());
        }
        let document = web_sys::window()
            .and_then(|w| w.document())
            .ok_or("no document")?;
        let url = web_sys::Url::create_object_url_with_blob(blob)
            .map_err(|_| "object url failed".to_string())?;
        let anchor: web_sys::HtmlAnchorElement = document
            .create_element("a")
            .map_err(|_| "anchor create failed".to_string())?
            .dyn_into()
            .map_err(|_| "anchor cast failed".to_string())?;
        anchor.set_href(&url);
        anchor.set_download(file_name);
        anchor.click();
        let _ = web_sys::Url::revoke_object_url(&url);
        Ok(())
    }

    /// The browser model store: the mirrored key space (which owns every CRUD and
    /// explorer method) plus this platform's real-file interchange lane.
    pub(super) struct IdbModelStore {
        core: MirrorStore,
    }

    impl ModelStore for IdbModelStore {
        #[cfg(feature = "automation")]
        fn files(&self, request: &brep_mcp_core::files::Request) -> Result<brep_mcp_core::files::Reply, String> {
            self.core.files(request)
        }
        #[cfg(feature = "automation")]
        fn files_settled(&self, request: &brep_mcp_core::files::Request) -> Option<Result<(), String>> { self.core.files_settled(request) }

        // --- delegated to the mirror ------------------------------------------
        fn backend_label(&self) -> String {
            self.core.backend_label()
        }
        fn plm_client(&self) -> Option<std::rc::Rc<crate::plm::client::PlmClient>> {
            self.core.plm_client()
        }
        fn plm_revision(&self, key: &str) -> Option<crate::plm::client::IndexEntry> {
            self.core.plm_revision(key)
        }
        fn note_checked_out(&self, key: &str) {
            self.core.note_checked_out(key)
        }
        fn plm_written_by_us(&self, key: &str) -> bool {
            self.core.plm_written_by_us(key)
        }
        fn refresh_plm_index(&self, keys: &[String], stale: bool) {
            self.core.refresh_plm_index(keys, stale)
        }
        fn remember_saved_document(&self, name: &str, contents: &str) {
            self.core.remember_saved_document(name, contents)
        }
        fn list(&self) -> Vec<String> {
            self.core.list()
        }
        fn read(&self, name: &str) -> Option<String> {
            self.core.read(name)
        }
        fn residency(&self, name: &str) -> super::Residency {
            self.core.residency(name)
        }
        fn canonical_identity(&self, name: &str) -> String {
            self.core.canonical_identity(name)
        }
        fn canonicalizer(&self) -> super::Canonicalizer {
            self.core.canonicalizer()
        }
        fn write(&self, name: &str, contents: &str) -> Result<(), String> {
            self.core.write(name, contents)
        }
        fn remove(&self, name: &str) -> Result<(), String> {
            self.core.remove(name)
        }
        fn mutation_generation(&self) -> u64 {
            self.core.mutation_generation()
        }
        fn take_persistence_errors(&self) -> Vec<String> {
            let mut errors: Vec<String> = BOOT_NOTICE.with(|n| n.borrow_mut().take()).into_iter().collect();
            errors.extend(self.core.take_persistence_errors());
            errors
        }
        fn take_failed_writes(&self) -> Vec<String> {
            self.core.take_failed_writes()
        }
        fn write_failed(&self, name: &str) -> bool {
            self.core.write_failed(name)
        }
        fn failed_write_base(&self, name: &str) -> Option<String> {
            self.core.failed_write_base(name)
        }
        fn write_if(&self, name: &str, contents: &str, expected: &str) -> Result<(), String> {
            self.core.write_if(name, contents, expected)
        }
        fn plm_session(&self) -> Option<crate::plm::connection::Session> {
            use crate::plm::connection::{parse_label, Keep, Session, Status};
            if let Some((url, username)) = parse_label(&self.core.backend_label()) {
                return Some(Session { status: Status::Connected { url, username }, keep: Keep::BrowserSession });
            }
            let location = web_sys::window()?.location();
            if !crate::plm::backend::served_by_plm(&location.pathname().ok()?) {
                return None;
            }
            let reason = BOOT_REASON.with(|r| r.borrow().clone());
            Some(Session { status: Status::NotConnected { url: location.origin().ok()?, reason }, keep: Keep::BrowserSession })
        }
        fn pending_writes(&self) -> usize {
            self.core.pending_writes()
        }
        fn pending_writes_except(&self, names: &[&str]) -> usize {
            self.core.pending_writes_except(names)
        }
        fn browser_location(&self) -> String {
            self.core.browser_location()
        }
        fn browser_entries(&self, extensions: &[&str]) -> Vec<BrowserEntry> {
            self.core.browser_entries(extensions)
        }
        fn browser_enter(&self, identity: &str) -> Result<(), String> {
            self.core.browser_enter(identity)
        }
        fn browser_up(&self) -> Result<(), String> {
            self.core.browser_up()
        }
        fn browser_home(&self) -> Result<(), String> {
            self.core.browser_home()
        }
        fn browser_root(&self) -> Result<(), String> {
            self.core.browser_root()
        }
        fn browser_navigate(&self, location: &str) -> Result<(), String> {
            self.core.browser_navigate(location)
        }
        fn browser_places(&self) -> Vec<BrowserPlace> {
            self.core.browser_places()
        }
        fn browser_create_dir(&self, name: &str) -> Result<(), String> {
            self.core.browser_create_dir(name)
        }
        fn browser_write(&self, name: &str, contents: &str) -> Result<String, String> {
            self.core.browser_write(name, contents)
        }

        // --- the browser's real-file lane -------------------------------------
        fn supports_file_interchange(&self) -> bool {
            true
        }

        fn begin_pick_file(&self) -> Result<(), String> {
            let input = pick_input().ok_or("the browser's file chooser is unavailable")?;
            // Clear so choosing the same file again still fires `change`.
            input.set_value("");
            input.click();
            Ok(())
        }

        fn take_picked_file(&self) -> Option<ImportedFile> {
            PICKED.with(|c| c.borrow_mut().take())
        }

        /// Offer the document as a `<name>.nbrep` download. The returned
        /// identity is the bare name (the browser owns where the download lands).
        fn export_file(&self, name: &str, contents: &str) -> Result<Option<String>, String> {
            let name = model_display_name(name);
            let file_name = super::model_file_name(&name);
            download(&file_name, super::media_type(&file_name), contents)?;
            Ok(Some(name))
        }

        fn begin_import(&self) -> Result<(), String> {
            let input =
                ensure_input(".nbrep,.fbrep,.tbrep").ok_or("file input unavailable")?;
            // Clear so re-selecting the same file still fires `change`.
            input.set_value("");
            input.click();
            Ok(())
        }

        fn take_import(&self) -> Option<ImportedFile> {
            IMPORTED.with(|c| c.borrow_mut().take())
        }

        // Format-typed interchange: the same hidden input, refiltered to the
        // requested extensions. The onchange handler stashes the file's real name
        // (its extension survives `model_display_name`, since that only strips
        // `.nbrep`), so the panel routes STEP imports by extension.
        fn begin_import_filtered(&self, filter: (&str, &[&str])) -> Result<(), String> {
            let accept = filter
                .1
                .iter()
                .map(|ext| format!(".{ext}"))
                .collect::<Vec<_>>()
                .join(",");
            let input = ensure_input(&accept).ok_or("file input unavailable")?;
            input.set_value("");
            input.click();
            Ok(())
        }

        /// Offer `contents` as a download under EXACTLY `file_name` (extension
        /// kept) — the foreign-format sibling of [`Self::export_file`]. The
        /// media type is the file's own ([`super::media_type`]), so a sheet
        /// leaves as `image/svg+xml` and not as anonymous bytes.
        fn export_file_named(&self, file_name: &str, contents: &str) -> Result<(), String> {
            download(file_name, super::media_type(file_name), contents)
        }

        /// The same, for bytes: `model/gltf-binary` for a GLB, `application/pdf`
        /// for a drawing sheet. It used to be glTF whatever the file was, which
        /// is why this lane could only ever carry one format.
        fn export_file_named_bytes(&self, file_name: &str, contents: &[u8]) -> Result<(), String> {
            download_bytes(file_name, super::media_type(file_name), contents)
        }
    }
}



