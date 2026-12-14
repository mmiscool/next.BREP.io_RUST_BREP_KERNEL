//! A hosted project's work, stored in the PLM (owner 2026-12-09, "The
//! project store").
//!
//! When the server runs project workspaces with the PLM store on
//! (`--project-workspaces-plm-store`), a project's room keeps no work of its
//! own on disk. Its models are real parts and its notes, images and board are
//! files, all in **one PLM folder owned by the project** ([`Db::project_folder`]),
//! and the room's disk is a working copy filled from here.
//!
//! * **Keyed by the room's path.** The room names things by their path in
//!   its folder (`Frame/bracket.nbrep`, `Canvas details/top.png`). A segment
//!   before the last is a folder inside the project folder, made on demand;
//!   the last is a part link (a model, `*.nbrep`) or a file.
//! * **A model is a part.** Its first save makes a part of the project's part
//!   type ([`crate::model::Project::part_type`]; unset, the server's first
//!   counter-numbered type), named after the file, linked into the folder
//!   following its newest revision. Every save after overwrites the document
//!   of that newest revision: no revision is made by a save, and a released
//!   revision is refused (a person starts the next one in the PLM). A save
//!   is refused while someone else has the revision checked out.
//! * **A file is replaced, not versioned.** A save replaces the file's bytes:
//!   the project folder's files keep one version.
//! * **Who.** Every write names the project member it is for (an editor or
//!   the owner) and whether an agent made it; the audit line says both. The
//!   room proves itself with its room token ([`crate::project_workspaces`]),
//!   never with a member's credentials.

use serde::Serialize;
use serde_json::Value;

use crate::attach::{self, Staged};
use crate::db::{now, Db, State};
use crate::model::{Actor, Attachment, EntityRef, FileVersion, NumberMode, Part, ProjectRole, User, WorkspaceEntry, WorkspaceKind, WorkspaceLink};
use crate::workspace::{blank, check_unique, clean_name, entry, folder_link, linked_folder, linked_object, part_link};
use crate::Error;

/// One save at a time for each project path. A model's first save checks
/// the path, creates the part, then links it: two saves of a new path at
/// once would each create a part. A room repeats a save whose answer it did
/// not get, while the first may still be running.
struct PathTurn(String);

static PATHS_BUSY: std::sync::Mutex<std::collections::BTreeSet<String>> = std::sync::Mutex::new(std::collections::BTreeSet::new());
static PATH_FREED: std::sync::Condvar = std::sync::Condvar::new();

impl PathTurn {
    fn take(project_id: &str, path: &str) -> PathTurn {
        let key = format!("{project_id}\n{path}");
        let mut busy = PATHS_BUSY.lock().unwrap_or_else(|e| e.into_inner());
        while busy.contains(&key) {
            busy = PATH_FREED.wait(busy).unwrap_or_else(|e| e.into_inner());
        }
        busy.insert(key.clone());
        PathTurn(key)
    }
}

impl Drop for PathTurn {
    fn drop(&mut self) {
        PATHS_BUSY.lock().unwrap_or_else(|e| e.into_inner()).remove(&self.0);
        PATH_FREED.notify_all();
    }
}

/// The extension of a model in the room.
pub const MODEL_EXTENSION: &str = ".nbrep";

/// Whether the room path `path` is a model (a part) rather than a file.
pub fn is_model(path: &str) -> bool {
    path.to_ascii_lowercase().ends_with(MODEL_EXTENSION)
}

/// Who a write is for: a member of the project who may change it, and
/// whether an agent they ran made it (`codex`, `claude`; empty: the member).
#[derive(Debug, Clone)]
pub struct Writer {
    pub user: User,
    pub agent: String,
}

impl Writer {
    /// The audit actor of this write.
    pub fn actor(&self) -> Actor {
        let via = if self.agent.is_empty() { "project room".to_string() } else { format!("project room, agent {}", self.agent) };
        Actor { user_id: self.user.id.clone(), username: self.user.username.clone(), via, ip: String::new() }
    }
}

/// One thing in the project's store, as the room sees it.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct StoreEntry {
    /// The room's path, `/`-separated.
    pub path: String,
    /// `model` or `file`.
    pub kind: &'static str,
    /// For a model: its part, number, newest revision and label.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub part: String,
    #[serde(skip_serializing_if = "String::is_empty")]
    pub number: String,
    #[serde(skip_serializing_if = "String::is_empty")]
    pub revision: String,
    #[serde(skip_serializing_if = "String::is_empty")]
    pub label: String,
    /// For a model: whether a save may write its document (a draft).
    pub editable: bool,
    /// A file's SHA-256, a model document's content hash.
    pub hash: String,
    pub size: u64,
    pub modified_at: crate::model::Timestamp,
    /// After an assembly's save: why the PLM did not publish its uses list
    /// (a child placed from no project model); the document is saved.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub uses_refused: Option<String>,
}

/// A room path split into folder names and the leaf name, each tidied; `..`
/// and empty segments refused.
fn split_path(path: &str) -> Result<(Vec<String>, String), Error> {
    let segments: Vec<&str> = path.split('/').collect();
    if path.trim().is_empty() || segments.iter().any(|s| s.trim().is_empty() || *s == "." || *s == "..") {
        return Err(Error::bad_request(format!("'{path}' is not a path in the project")));
    }
    let mut names = Vec::with_capacity(segments.len());
    for segment in &segments {
        let name = clean_name(segment)?;
        if name != *segment {
            return Err(Error::bad_request(format!("'{segment}' cannot be a name in the PLM")));
        }
        names.push(name);
    }
    let leaf = names.pop().unwrap_or_default();
    Ok((names, leaf))
}

/// The link named `name` (ignoring ASCII case) in the folder `parent`.
fn child<'a>(state: &'a State, parent: &str, name: &str) -> Option<&'a WorkspaceEntry> {
    state.workspace.iter().find(|e| e.parent == parent && e.kind == WorkspaceKind::Link && e.name.eq_ignore_ascii_case(name))
}

/// The folder `dirs` below `top`, or `None` when one is missing.
fn find_folder(state: &State, top: &str, dirs: &[String]) -> Option<String> {
    let mut at = top.to_string();
    for name in dirs {
        at = linked_folder(child(state, &at, name)?)?.to_string();
    }
    Some(at)
}

/// The folder `dirs` below `top`, each made when missing, owned by `owner`.
fn make_folders(state: &mut State, top: &str, dirs: &[String], owner: &str) -> Result<String, Error> {
    let mut at = top.to_string();
    for name in dirs {
        at = match child(state, &at, name) {
            Some(link) => linked_folder(link)
                .ok_or_else(|| Error::conflict(format!("'{name}' in the project is not a folder")))?
                .to_string(),
            None => {
                check_unique(state, owner, &at, name, "")?;
                let folder = blank(owner, "", name.clone(), WorkspaceKind::Folder);
                let link = folder_link(owner, &at, &folder);
                let id = folder.id.clone();
                state.workspace.push(folder);
                state.workspace.push(link);
                id
            }
        };
    }
    Ok(at)
}

fn project<'a>(state: &'a State, id: &str) -> Result<&'a crate::model::Project, Error> {
    state.projects.iter().find(|p| p.id == id).ok_or_else(|| Error::not_found("project"))
}

/// The project's folder, which must exist ([`Db::project_folder`] makes it).
fn folder_of(state: &State, project_id: &str) -> Result<String, Error> {
    let p = project(state, project_id)?;
    p.folder
        .as_deref()
        .filter(|f| state.workspace.get(f).is_some_and(|e| e.kind == WorkspaceKind::Folder))
        .map(str::to_string)
        .ok_or_else(|| Error::conflict("the project has no PLM folder yet: start its workspace"))
}

/// The part type the project's models are made as, and the number a new
/// model `stem` gets under it (empty: the type's counter decides).
fn part_type_for(state: &State, project_id: &str, stem: &str) -> Result<(String, String), Error> {
    let p = project(state, project_id)?;
    let chosen = if p.part_type.trim().is_empty() {
        state
            .part_types
            .iter()
            .find(|t| t.mode == NumberMode::Counter)
            .ok_or_else(|| Error::conflict("this server has no counter-numbered part type for the project's models: set the project's part type"))?
    } else {
        state
            .part_type(p.part_type.trim())
            .ok_or_else(|| Error::conflict(format!("the project's part type '{}' no longer exists: choose another", p.part_type)))?
    };
    let number = match chosen.mode {
        NumberMode::Counter | NumberMode::Script { .. } => String::new(),
        _ => stem.to_string(),
    };
    Ok((chosen.id.clone(), number))
}

/// A model's view, at `path`.
fn model_entry(state: &State, path: String, link: &WorkspaceLink) -> Option<StoreEntry> {
    let part = state.part(&link.part_id)?;
    let revision = if link.revision_id.is_empty() { part.latest() } else { part.revision(&link.revision_id) }?;
    Some(StoreEntry {
        path,
        kind: "model",
        part: part.id.clone(),
        number: part.number.clone(),
        revision: revision.id.clone(),
        label: revision.label.clone(),
        editable: revision.lifecycle.is_editable(),
        hash: revision.content_hash.clone(),
        size: revision.size,
        modified_at: revision.modified_at,
        uses_refused: None,
    })
}

fn file_entry(path: String, file: &WorkspaceEntry) -> Option<StoreEntry> {
    let v = file.versions.last()?;
    Some(StoreEntry {
        path,
        kind: "file",
        part: String::new(),
        number: String::new(),
        revision: String::new(),
        label: String::new(),
        editable: true,
        hash: v.sha256.clone(),
        size: v.size,
        modified_at: file.modified_at,
        uses_refused: None,
    })
}

/// Everything below the folder `at`, its paths prefixed with `prefix`.
fn walk(state: &State, at: &str, prefix: &str, out: &mut Vec<StoreEntry>, depth: usize) {
    if depth > 32 {
        return;
    }
    let mut links: Vec<&WorkspaceEntry> = state.workspace.iter().filter(|e| e.parent == at && e.kind == WorkspaceKind::Link).collect();
    links.sort_by(|a, b| a.name.cmp(&b.name));
    for link in links {
        let path = format!("{prefix}{}", link.name);
        let Some(l) = link.link.as_ref() else { continue };
        if let Some(folder) = linked_folder(link) {
            walk(state, folder, &format!("{path}/"), out, depth + 1);
        } else if part_link(l) {
            out.extend(model_entry(state, path, l));
        } else if let Some(file) = linked_object(link).and_then(|f| state.workspace.get(f)) {
            out.extend(file_entry(path, file));
        }
    }
}

/// The link at `path` in the project's folder.
fn at_path<'a>(state: &'a State, project_id: &str, path: &str) -> Result<Option<&'a WorkspaceEntry>, Error> {
    let top = folder_of(state, project_id)?;
    let (dirs, leaf) = split_path(path)?;
    Ok(find_folder(state, &top, &dirs).and_then(|f| child(state, &f, &leaf)))
}

// ===========================================================================
// Assemblies: children placed by room path, kept in the PLM as pinned revisions
// ===========================================================================

/// The room path a CAD `sourceKey` names: the room's CAD keys a component by
/// its document's name in the room (`Frame/arm.nbrep`).
fn room_path(key: &str) -> String {
    let path = key.strip_prefix("/models/").unwrap_or(key).trim_start_matches('/');
    if is_model(path) { path.to_string() } else { format!("{path}{MODEL_EXTENSION}") }
}

/// The part of the model at room path `path`, if the project has one there.
fn model_part(state: &State, project_id: &str, path: &str) -> Option<String> {
    let link = at_path(state, project_id, path).ok().flatten()?;
    link.link.as_ref().filter(|l| part_link(l)).map(|l| l.part_id.clone())
}

/// Each model of the project, by part: its room path.
fn model_paths(state: &State, project_id: &str) -> std::collections::HashMap<String, String> {
    let mut out = Vec::new();
    if let Ok(top) = folder_of(state, project_id) {
        walk(state, &top, "", &mut out, 0);
    }
    out.into_iter().filter(|e| e.kind == "model").map(|e| (e.part, e.path)).collect()
}

/// Whether `entry` is the same placement as `before`: the room's CAD did not
/// refresh it (its signature, else its embedded copy, is unchanged).
fn same_placement(before: &Value, entry: &Value) -> bool {
    let signature = |v: &Value| v.get("sourceSignature").and_then(Value::as_str).unwrap_or_default().to_string();
    if !signature(entry).is_empty() || !signature(before).is_empty() {
        return signature(entry) == signature(before);
    }
    before.get("document") == entry.get("document")
}

/// A save of an assembly from the room: each child it places from a project
/// model by room path becomes that part's PLM revision (`part/<id>/rev/<id>`),
/// so the PLM derives the uses list and BOM as for any assembly saved to it.
/// A child keeps the revision it was placed at while its placement is
/// unchanged; a new placement, or one the room refreshed (Update components),
/// takes the part's newest revision. A key that is already a PLM revision is
/// kept. Answers whether the document changed.
fn pin_children(state: &State, project_id: &str, own_part: &str, stored: Option<&Value>, document: &mut Value) -> bool {
    let Some(library) = document.get_mut("partsLibrary").and_then(Value::as_object_mut) else { return false };
    let mut changed = false;
    for (name, entry) in library.iter_mut() {
        let Some(key) = entry.get("sourceKey").and_then(Value::as_str) else { continue };
        if key.is_empty() || crate::identity::split_key(key).is_some() {
            continue;
        }
        let Some(part_id) = model_part(state, project_id, &room_path(key)) else { continue };
        let Some(part) = state.part(&part_id).filter(|p| p.id != own_part) else { continue };
        let pinned = stored
            .and_then(|d| d.get("partsLibrary")?.get(name))
            .filter(|before| same_placement(before, entry))
            .and_then(|before| crate::identity::split_key(before.get("sourceKey")?.as_str()?))
            .filter(|(p, r)| *p == part.id && part.revision(r).is_some())
            .map(|(_, r)| r);
        let Some(revision) = pinned.or_else(|| part.latest().map(|r| r.id.clone())) else { continue };
        entry["sourceKey"] = Value::String(crate::identity::document_key(&part.id, &revision));
        changed = true;
    }
    changed
}

/// The room's view of a model's document: each child placed at a project
/// model's PLM revision is keyed by that model's room path again, so the
/// room's CAD finds it in its working copy. The pin stays in the PLM's copy.
fn unpin_children(paths: &std::collections::HashMap<String, String>, document: &mut Value) -> bool {
    let Some(library) = document.get_mut("partsLibrary").and_then(Value::as_object_mut) else { return false };
    let mut changed = false;
    for entry in library.values_mut() {
        let Some((part, _)) = entry.get("sourceKey").and_then(Value::as_str).and_then(crate::identity::split_key) else { continue };
        if let Some(path) = paths.get(&part) {
            entry["sourceKey"] = Value::String(path.clone());
            changed = true;
        }
    }
    changed
}

/// A placed child with something newer in the PLM ([`Db::store_check_updates`]).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ChildUpdate {
    /// The parts-library entry (what `update-child` names).
    pub entry: String,
    /// The child's room path, if the project has it.
    pub path: String,
    pub part: String,
    pub number: String,
    /// The revision placed, and the part's newest.
    pub placed: String,
    pub newest: String,
    pub newest_lifecycle: String,
    /// What is newer, in a sentence.
    pub reason: String,
}

/// Whether an assembly carries an electrical sheet or harness, whose
/// references a refresh must follow in the CAD app.
fn has_sheets(document: &Value) -> bool {
    ["diagram", "pcb"].iter().any(|block| document.get(*block).is_some_and(|v| !v.is_null()))
        || document["wireHarness"]["connections"].as_array().is_some_and(|c| !c.is_empty())
}

impl Db {
    fn store_entity(&self, project_id: &str) -> EntityRef {
        let name = self.read(|state| project(state, project_id).map(|p| p.name.clone()).unwrap_or_default());
        EntityRef { kind: "project".into(), id: project_id.into(), label: name, part_id: String::new() }
    }

    fn store_record(&self, writer: &Writer, project_id: &str, action: &str, detail: String) {
        let entity = self.store_entity(project_id);
        crate::audit::as_actor(writer.actor(), || self.record(action, entity, detail));
    }

    /// The project's PLM folder, made the first time: a folder owned by the
    /// project's owner, named after the project and linked at the top of the
    /// owner's Home. Made again if someone deleted it.
    pub fn project_folder(&self, project_id: &str) -> Result<String, Error> {
        let id = project_id.to_string();
        self.mutate(move |state| {
            if let Ok(folder) = folder_of(state, &id) {
                return Ok(folder);
            }
            let p = project(state, &id)?.clone();
            let name = clean_name(&p.name)?;
            let folder = blank(&p.owner, "", name.clone(), WorkspaceKind::Folder);
            let mut link = folder_link(&p.owner, "", &folder);
            let mut n = 2;
            while check_unique(state, &p.owner, "", &link.name, "").is_err() {
                link.name = format!("{name} ({n})");
                n += 1;
            }
            let folder_id = folder.id.clone();
            state.workspace.push(folder);
            state.workspace.push(link);
            let p = state.projects.iter_mut().find(|q| q.id == id).ok_or_else(|| Error::not_found("project"))?;
            p.folder = Some(folder_id.clone());
            Ok(folder_id)
        })
    }

    /// The writer for member `username` of project `project_id`: an editor
    /// or the owner of a project that is not archived.
    pub fn store_writer(&self, project_id: &str, username: &str, agent: &str) -> Result<Writer, Error> {
        let agent = agent.trim();
        if !agent.is_empty() && !agent.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_') {
            return Err(Error::bad_request("an agent is named by one word"));
        }
        self.read(|state| {
            let p = project(state, project_id)?;
            let user = state
                .user_by_name(username.trim())
                .filter(|u| u.active)
                .ok_or_else(|| Error::forbidden(format!("'{username}' is not a member of the project")))?;
            match p.role_of(&user.id) {
                Some(ProjectRole::Owner | ProjectRole::Editor) if !p.archived => Ok(Writer { user: user.clone(), agent: agent.to_string() }),
                Some(_) if p.archived => Err(Error::conflict("the project is archived")),
                Some(_) => Err(Error::forbidden(format!("{} is a viewer of the project and cannot change its work", user.username))),
                None => Err(Error::forbidden(format!("'{username}' is not a member of the project"))),
            }
        })
    }

    /// Every model and file in the project's folder, by path.
    pub fn store_manifest(&self, project_id: &str) -> Result<Vec<StoreEntry>, Error> {
        self.read(|state| {
            let top = folder_of(state, project_id)?;
            let mut out = Vec::new();
            walk(state, &top, "", &mut out, 0);
            Ok(out)
        })
    }

    /// The bytes at `path`: a model's document or a file's current version;
    /// `None` when nothing is there (or a model has no document yet).
    pub fn store_read(&self, project_id: &str, path: &str) -> Result<Option<Vec<u8>>, Error> {
        let found = self.read(|state| -> Result<Option<(bool, String)>, Error> {
            let Some(link) = at_path(state, project_id, path)? else { return Ok(None) };
            let Some(l) = link.link.as_ref() else { return Ok(None) };
            if part_link(l) {
                let Some(e) = model_entry(state, path.to_string(), l) else { return Ok(None) };
                return Ok(Some((true, crate::identity::document_key(&e.part, &e.revision))));
            }
            let sha = linked_object(link).and_then(|f| state.workspace.get(f)).and_then(|f| f.versions.last()).map(|v| v.sha256.clone());
            Ok(sha.map(|s| (false, s)))
        })?;
        match found {
            None => Ok(None),
            Some((true, key)) => {
                let Some(text) = self.read_document(&key)? else { return Ok(None) };
                let Ok(mut document) = serde_json::from_str::<Value>(&text) else { return Ok(Some(text.into_bytes())) };
                let paths = self.read(|state| model_paths(state, project_id));
                if unpin_children(&paths, &mut document) {
                    return serde_json::to_vec(&document).map(Some).map_err(Error::internal);
                }
                Ok(Some(text.into_bytes()))
            }
            Some((false, sha)) if attach::is_sha256(&sha) => match std::fs::read(attach::blob_path(self.root(), &sha)) {
                Ok(bytes) => Ok(Some(bytes)),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
                Err(e) => Err(Error::internal(e)),
            },
            Some(_) => Ok(None),
        }
    }

    /// Put a file at `path`: made when new, its bytes replaced when not (no
    /// version kept). A model path is refused here ([`Db::store_put_model`]).
    pub fn store_put_file(&self, project_id: &str, writer: &Writer, path: &str, media_type: &str, staged: Staged) -> Result<StoreEntry, Error> {
        let _one = PathTurn::take(project_id, path);
        if is_model(path) {
            return Err(Error::bad_request("a model is saved as a part, not a file"));
        }
        let (dirs, leaf) = split_path(path)?;
        let media_type = attach::clean_media_type(media_type);
        let (id, user, root, path_owned) = (project_id.to_string(), writer.user.id.clone(), self.root().to_path_buf(), path.to_string());
        let (entry, replaced) = self.mutate(move |state| {
            let top = folder_of(state, &id)?;
            let owner = entry(state, &top)?.owner.clone();
            let parent = make_folders(state, &top, &dirs, &owner)?;
            let at = now();
            let version = FileVersion {
                version: 1,
                sha256: staged.sha256.clone(),
                size: staged.size,
                media_type,
                uploaded_by: user.clone(),
                uploaded_at: at,
                restored_from: None,
            };
            let existing = child(state, &parent, &leaf).cloned();
            let (file_id, replaced) = match existing {
                Some(link) => {
                    let Some(file_id) = link.link.as_ref().map(|l| l.file_id.clone()).filter(|f| !f.is_empty()) else {
                        return Err(Error::conflict(format!("'{path_owned}' in the project is not a file")));
                    };
                    attach::place(&root, &staged)?;
                    let file = state.workspace.get_mut(&file_id).ok_or_else(|| Error::not_found("file"))?;
                    let old: Vec<String> = file.versions.iter().map(|v| v.sha256.clone()).collect();
                    file.versions = vec![version];
                    file.modified_at = at;
                    for sha in old.iter().filter(|s| **s != staged.sha256) {
                        attach::remove_if_unreferenced(state, &root, sha)?;
                    }
                    (file_id, true)
                }
                None => {
                    check_unique(state, &owner, &parent, &leaf, "")?;
                    attach::place(&root, &staged)?;
                    let mut file = blank(&owner, "", leaf.clone(), WorkspaceKind::File);
                    file.versions.push(version);
                    let link = folder_link(&owner, &parent, &file);
                    let file_id = file.id.clone();
                    state.workspace.push(file);
                    state.workspace.push(link);
                    (file_id, false)
                }
            };
            let file = state.workspace.get(&file_id).ok_or_else(|| Error::not_found("file"))?;
            Ok((file_entry(path_owned.clone(), file).ok_or_else(|| Error::internal("a file with no version"))?, replaced))
        })?;
        self.store_record(writer, project_id, if replaced { "store-file-replace" } else { "store-file-create" }, path.to_string());
        Ok(entry)
    }

    /// Save a model at `path`: its first save makes the part, every save
    /// writes the document of the part's newest revision. Refused when that
    /// revision is released (a person starts a new one) or checked out by
    /// someone other than the writer. `expected`, when given, is the content
    /// hash the room last read or wrote: a document saved meanwhile from
    /// elsewhere is not overwritten.
    pub fn store_put_model(&self, project_id: &str, writer: &Writer, path: &str, body: &str, expected: Option<&str>) -> Result<StoreEntry, Error> {
        // A room sends a save again when the answer to the first was lost:
        // the second waits for the first, then finds its part.
        let _one = PathTurn::take(project_id, path);
        if !is_model(path) {
            return Err(Error::bad_request(format!("a model's path ends in {MODEL_EXTENSION}")));
        }
        let Ok(mut document) = serde_json::from_str::<Value>(body) else {
            return Err(Error::bad_request("a model must be a CAD document (JSON)"));
        };
        let (dirs, leaf) = split_path(path)?;
        let existing = self.read(|state| at_path(state, project_id, path).map(|l| l.cloned()))?;
        let (part_id, created) = match existing {
            Some(link) => match link.link.as_ref().filter(|l| part_link(l)) {
                Some(l) => (l.part_id.clone(), false),
                None => return Err(Error::conflict(format!("'{path}' in the project is not a model"))),
            },
            None => {
                let stem = leaf[..leaf.len() - MODEL_EXTENSION.len()].to_string();
                if stem.trim().is_empty() {
                    return Err(Error::bad_request("a model needs a name"));
                }
                // Refuse a path that cannot be placed before a part number is spent on it.
                self.read(|state| -> Result<(), Error> {
                    let mut at = folder_of(state, project_id)?;
                    for name in &dirs {
                        match child(state, &at, name) {
                            None => return Ok(()),
                            Some(link) => match linked_folder(link) {
                                Some(folder) => at = folder.to_string(),
                                None => return Err(Error::conflict(format!("'{name}' in the project is not a folder"))),
                            },
                        }
                    }
                    Ok(())
                })?;
                let (part_type, number) = self.read(|state| part_type_for(state, project_id, &stem))?;
                let spec = crate::db::PartSpec { part_type, number, name: stem, ..crate::db::PartSpec::default() };
                let part = crate::audit::as_actor(writer.actor(), || self.create_part_with(&writer.user, &spec))?;
                let (id, part_id, leaf) = (project_id.to_string(), part.id.clone(), leaf.clone());
                self.mutate(move |state| {
                    let top = folder_of(state, &id)?;
                    let owner = entry(state, &top)?.owner.clone();
                    let parent = make_folders(state, &top, &dirs, &owner)?;
                    check_unique(state, &owner, &parent, &leaf, "")?;
                    let mut link = blank(&owner, &parent, leaf, WorkspaceKind::Link);
                    link.link = Some(WorkspaceLink { part_id, ..WorkspaceLink::default() });
                    state.workspace.push(link);
                    Ok(())
                })?;
                (part.id, true)
            }
        };
        let (revision_id, current) = self.read(|state| -> Result<(String, String), Error> {
            let part: &Part = state.part(&part_id).ok_or_else(|| Error::not_found("part"))?;
            let revision = part.latest().ok_or_else(|| Error::not_found("revision"))?;
            if !revision.lifecycle.is_editable() {
                return Err(Error::conflict(format!(
                    "{} revision {} is {}: a model save does not make a new revision. Start the next revision in the PLM, then save again.",
                    part.number,
                    revision.label,
                    revision.lifecycle.as_str()
                )));
            }
            if let Some(lock) = revision.lock.as_ref().filter(|l| l.user_id != writer.user.id) {
                let holder = state.user(&lock.user_id).map(|u| u.username.clone()).unwrap_or_else(|| "another user".into());
                return Err(Error::conflict(format!("{} revision {} is checked out by {holder}: not saved", part.number, revision.label)));
            }
            Ok((revision.id.clone(), revision.content_hash.clone()))
        })?;
        let expected = expected.filter(|e| !e.is_empty() && !created && !current.is_empty());
        let stored = if created { None } else { self.read_document(&crate::identity::document_key(&part_id, &revision_id))?.and_then(|t| serde_json::from_str::<Value>(&t).ok()) };
        let pinned = self.read(|state| pin_children(state, project_id, &part_id, stored.as_ref(), &mut document));
        let pinned_body = if pinned { Some(serde_json::to_string(&document).map_err(Error::internal)?) } else { None };
        let body = pinned_body.as_deref().unwrap_or(body);
        let (_, uses_refused) = crate::audit::as_actor(writer.actor(), || self.write_document_deriving(&part_id, &revision_id, body, expected))?;
        self.store_record(writer, project_id, if created { "store-model-create" } else { "store-model-save" }, path.to_string());
        self.read(|state| {
            let link = WorkspaceLink { part_id: part_id.clone(), ..WorkspaceLink::default() };
            model_entry(state, path.to_string(), &link).ok_or_else(|| Error::not_found("part"))
        })
        .map(|entry| StoreEntry { uses_refused, ..entry })
    }

    /// Remove what is at `path` from the project's folder: a file goes, a
    /// model's link goes (its part, a PLM record, stays). `false` when
    /// nothing was there.
    pub fn store_remove(&self, project_id: &str, writer: &Writer, path: &str) -> Result<bool, Error> {
        let (id, path_owned, root) = (project_id.to_string(), path.to_string(), self.root().to_path_buf());
        let removed = self.mutate(move |state| {
            let Some(link) = at_path(state, &id, &path_owned)?.cloned() else { return Ok(None) };
            if linked_folder(&link).is_some() {
                return Err(Error::bad_request(format!("'{path_owned}' is a folder")));
            }
            // A model's part stays (the PLM never deletes a part); one that
            // was ever released is not taken out of the project by the room.
            let mut part_number = String::new();
            if let Some(part) = link.link.as_ref().filter(|l| part_link(l)).and_then(|l| state.part(&l.part_id)) {
                if part.revisions.iter().any(|r| !r.lifecycle.is_editable()) {
                    return Err(Error::conflict(format!(
                        "{} has a released revision: the room does not remove it from the project. A person withdraws it in the PLM.",
                        part.number
                    )));
                }
                part_number = part.number.clone();
            }
            let mut doomed = std::collections::BTreeSet::from([link.id.clone()]);
            let mut blobs = Vec::new();
            if let Some(file) = link.link.as_ref().map(|l| l.file_id.clone()).filter(|f| !f.is_empty()) {
                let others = state.workspace.iter().any(|e| e.id != link.id && linked_object(e) == Some(file.as_str()));
                if !others {
                    if let Some(f) = state.workspace.get(&file) {
                        blobs.extend(f.versions.iter().map(|v| v.sha256.clone()));
                    }
                    doomed.insert(file);
                }
            }
            state.workspace.remove(&doomed);
            for sha in &blobs {
                attach::remove_if_unreferenced(state, &root, sha)?;
            }
            Ok(Some(part_number))
        })?;
        match &removed {
            Some(number) if !number.is_empty() => self.store_record(writer, project_id, "store-remove", format!("{path}: the room removed the model; part {number} stays in the PLM with no project link")),
            Some(_) => self.store_record(writer, project_id, "store-remove", path.to_string()),
            None => {}
        }
        Ok(removed.is_some())
    }

    /// Attach a file to the part of the model at `model_path`, under the name
    /// `name`; an attachment of that name already there is replaced.
    pub fn store_attach(&self, project_id: &str, writer: &Writer, model_path: &str, name: &str, media_type: &str, staged: Staged) -> Result<Attachment, Error> {
        let name = attach::clean_name(name)?;
        let media_type = attach::clean_media_type(media_type);
        let (id, path, root, user) = (project_id.to_string(), model_path.to_string(), self.root().to_path_buf(), writer.user.id.clone());
        let name_owned = name.clone();
        let made = self.mutate(move |state| {
            let link = at_path(state, &id, &path)?.cloned().ok_or_else(|| Error::not_found(format!("model '{path}'")))?;
            let part_id = link.link.as_ref().filter(|l| part_link(l)).map(|l| l.part_id.clone()).ok_or_else(|| Error::bad_request(format!("'{path}' is not a model")))?;
            attach::place(&root, &staged)?;
            let kind = if media_type.starts_with("image/") { "image" } else { "other" };
            let attachment = Attachment {
                id: crate::auth::new_id(),
                name: name_owned.clone(),
                media_type,
                size: staged.size,
                sha256: staged.sha256.clone(),
                kind: kind.into(),
                note: String::new(),
                uploaded_by: user,
                uploaded_at: now(),
            };
            let part = state.parts.get_mut(&part_id).ok_or_else(|| Error::not_found("part"))?;
            let old: Vec<String> = part.attachments.iter().filter(|a| a.name.eq_ignore_ascii_case(&name_owned)).map(|a| a.sha256.clone()).collect();
            part.attachments.retain(|a| !a.name.eq_ignore_ascii_case(&name_owned));
            part.attachments.push(attachment.clone());
            for sha in old.iter().filter(|s| **s != attachment.sha256) {
                attach::remove_if_unreferenced(state, &root, sha)?;
            }
            Ok(attachment)
        })?;
        self.store_record(writer, project_id, "store-attach", format!("{name} on {model_path}"));
        Ok(made)
    }
    /// Move what is at `from` to `to` in the project's folder (folders made
    /// on demand). A model's part keeps its number; while it has never been
    /// released its name follows the file name, as on its first save.
    pub fn store_rename(&self, project_id: &str, writer: &Writer, from: &str, to: &str) -> Result<StoreEntry, Error> {
        if is_model(from) != is_model(to) {
            return Err(Error::bad_request(format!("'{from}' and '{to}' must both be models ({MODEL_EXTENSION}) or both files")));
        }
        let (dirs, leaf) = split_path(to)?;
        let (id, from_owned, to_owned, stem) = (project_id.to_string(), from.to_string(), to.to_string(), leaf.trim_end_matches(MODEL_EXTENSION).to_string());
        let renamed_part = self.mutate(move |state| -> Result<Option<String>, Error> {
            let link = at_path(state, &id, &from_owned)?.cloned().ok_or_else(|| Error::not_found(format!("'{from_owned}' in the project")))?;
            if linked_folder(&link).is_some() {
                return Err(Error::bad_request(format!("'{from_owned}' is a folder")));
            }
            if at_path(state, &id, &to_owned)?.is_some() {
                return Err(Error::conflict(format!("'{to_owned}' is already in the project")));
            }
            let top = folder_of(state, &id)?;
            let owner = entry(state, &top)?.owner.clone();
            let parent = make_folders(state, &top, &dirs, &owner)?;
            check_unique(state, &owner, &parent, &leaf, &link.id)?;
            let Some(moved) = state.workspace.get_mut(&link.id) else { return Err(Error::not_found("link")) };
            moved.parent = parent;
            moved.name = leaf.clone();
            moved.modified_at = now();
            let part = link.link.as_ref().filter(|l| part_link(l)).map(|l| l.part_id.clone());
            Ok(part.filter(|p| state.part(p).is_some_and(|p| p.revisions.iter().all(|r| r.lifecycle.is_editable()))))
        })?;
        if let Some(part) = renamed_part {
            crate::audit::as_actor(writer.actor(), || self.update_part(&part, &serde_json::json!({ "name": stem })))?;
        }
        self.store_record(writer, project_id, "store-rename", format!("{from} to {to}"));
        self.read(|state| {
            let mut out = Vec::new();
            let top = folder_of(state, project_id)?;
            walk(state, &top, "", &mut out, 0);
            out.into_iter().find(|e| e.path == to).ok_or_else(|| Error::not_found(format!("'{to}'")))
        })
    }

    /// The model at `model_path` and its document as the PLM keeps it.
    fn stored_model(&self, project_id: &str, model_path: &str) -> Result<(StoreEntry, Value), Error> {
        let entry = self.read(|state| -> Result<StoreEntry, Error> {
            let link = at_path(state, project_id, model_path)?.ok_or_else(|| Error::not_found(format!("model '{model_path}'")))?;
            let l = link.link.as_ref().filter(|l| part_link(l)).ok_or_else(|| Error::bad_request(format!("'{model_path}' is not a model")))?;
            model_entry(state, model_path.to_string(), l).ok_or_else(|| Error::not_found("part"))
        })?;
        let text = self
            .read_document(&crate::identity::document_key(&entry.part, &entry.revision))?
            .ok_or_else(|| Error::not_found(format!("'{model_path}' has no document yet")))?;
        let document = serde_json::from_str(&text).map_err(|_| Error::conflict(format!("'{model_path}' is not a CAD document")))?;
        Ok((entry, document))
    }

    /// The children the assembly at `model_path` places that have something
    /// newer in the PLM: a newer revision of the part, or a save of the
    /// placed revision since it was placed (its signature no longer matches,
    /// the comparison the CAD app's Update components makes). Nothing changes.
    pub fn store_check_updates(&self, project_id: &str, model_path: &str) -> Result<Vec<ChildUpdate>, Error> {
        let (_, document) = self.stored_model(project_id, model_path)?;
        let Some(library) = document.get("partsLibrary").and_then(Value::as_object) else { return Ok(Vec::new()) };
        let paths = self.read(|state| model_paths(state, project_id));
        let mut out = Vec::new();
        for (name, entry) in library {
            let Some((part_id, placed)) = entry.get("sourceKey").and_then(Value::as_str).and_then(crate::identity::split_key) else { continue };
            let found = self.read(|state| {
                let part = state.part(&part_id)?;
                let placed = part.revision(&placed)?;
                let newest = part.latest()?;
                Some((part.number.clone(), placed.id.clone(), placed.label.clone(), newest.id.clone(), newest.label.clone(), newest.lifecycle.as_str().to_string()))
            });
            let Some((number, placed_id, placed_label, newest_id, newest_label, newest_lifecycle)) = found else { continue };
            let reason = if newest_id != placed_id {
                format!("{number} revision {newest_label} ({newest_lifecycle}) is newer than the placed revision {placed_label}")
            } else {
                let signature = entry.get("sourceSignature").and_then(Value::as_str).unwrap_or_default();
                let current = self
                    .read_document(&crate::identity::document_key(&part_id, &placed_id))?
                    .and_then(|t| serde_json::from_str::<Value>(&t).ok())
                    .map(|d| format!("{:016x}", brep_kernel::stable_json_hash(&d)));
                match current {
                    Some(current) if current != signature => format!("{number} revision {placed_label} was saved since it was placed"),
                    _ => continue,
                }
            };
            out.push(ChildUpdate {
                entry: name.clone(),
                path: paths.get(&part_id).cloned().unwrap_or_default(),
                part: part_id,
                number,
                placed: placed_label,
                newest: newest_label,
                newest_lifecycle,
                reason,
            });
        }
        Ok(out)
    }

    /// Update one placed child of the assembly at `model_path` to its part's
    /// newest revision, as the CAD app's Update components refreshes an entry
    /// (the embedded copy, its signature, the saved rows followed when the
    /// build is the same, else the snapshot cleared), and save the assembly
    /// (its uses list follows). Nothing else in it changes. An assembly with
    /// an electrical sheet or harness is refused: the CAD app follows those.
    pub fn store_update_child(&self, project_id: &str, writer: &Writer, model_path: &str, entry_name: &str) -> Result<StoreEntry, Error> {
        let (model, mut document) = self.stored_model(project_id, model_path)?;
        if has_sheets(&document) {
            return Err(Error::conflict(format!(
                "'{model_path}' has an electrical sheet or harness: update its components in CAD (Update components), then save"
            )));
        }
        let Some((part_id, _)) = document["partsLibrary"][entry_name]["sourceKey"].as_str().and_then(crate::identity::split_key) else {
            return Err(Error::bad_request(format!("'{entry_name}' in '{model_path}' places no PLM revision")));
        };
        let (number, newest, label) = self.read(|state| -> Result<(String, String, String), Error> {
            let part = state.part(&part_id).ok_or_else(|| Error::not_found("part"))?;
            let newest = part.latest().ok_or_else(|| Error::not_found("revision"))?;
            Ok((part.number.clone(), newest.id.clone(), newest.label.clone()))
        })?;
        let key = crate::identity::document_key(&part_id, &newest);
        let child: Value = self
            .read_document(&key)?
            .and_then(|t| serde_json::from_str(&t).ok())
            .ok_or_else(|| Error::conflict(format!("{number} revision {label} has no document to place")))?;
        let entry = &mut document["partsLibrary"][entry_name];
        let old = std::mem::take(&mut entry["document"]);
        let rebuild = !brep_kernel::same_build(&old, &child);
        brep_kernel::follow_saved_rows_known(entry, &old, &child, !rebuild);
        entry["sourceSignature"] = Value::String(format!("{:016x}", brep_kernel::stable_json_hash(&child)));
        entry["document"] = child;
        entry["sourceKey"] = Value::String(key);
        if rebuild {
            entry["snapshot"] = Value::String(String::new());
        }
        let body = serde_json::to_string(&document).map_err(Error::internal)?;
        let saved = self.store_put_model(project_id, writer, model_path, &body, Some(&model.hash))?;
        self.store_record(writer, project_id, "store-update-child", format!("{model_path}: {entry_name} to {number} revision {label}"));
        Ok(saved)
    }
}

// ===========================================================================
// Run history
// ===========================================================================

/// A room's run history in the PLM: one record per run (the brief, the
/// agent's reply, which model it ran with, a goal turn and its report), sent
/// by the room when a run ends or its queue, hold or goal changes, and read
/// back when the room starts. So a room stop (its working copy goes) keeps
/// the record of what the agent did and why a goal paused.
///
/// The records are files beside the project's canvas,
/// `<data>/projects/<id>/history/<run>.json`: in the backup with the canvas,
/// never in the metadata held in memory. The room decides what a record
/// holds and leaves out anything secret; the PLM bounds its size and count.
/// Only the project's running room reads or writes them (its room token);
/// people see them in the room, which only the project's members reach.
pub const HISTORY_DIR: &str = "history";
/// The largest run record the PLM keeps, in bytes.
pub const RUN_RECORD_MAX: usize = 64 * 1024;
/// The newest this many run records of a project are kept; older ones are
/// removed as new ones arrive.
pub const RUN_RECORDS_KEPT: usize = 300;

static HISTORY_TURN: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// A room's run id: the milliseconds it was made at (20 digits, so the
/// names sort by age) and a short random tail.
pub fn valid_run_id(id: &str) -> bool {
    let Some((millis, tail)) = id.split_once('-') else { return false };
    millis.len() == 20
        && millis.bytes().all(|b| b.is_ascii_digit())
        && (1..=32).contains(&tail.len())
        && tail.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-')
}

fn history_dir(data: &std::path::Path, project_id: &str) -> Result<std::path::PathBuf, Error> {
    Ok(crate::project_workspaces::paths(data, project_id)?.root.join(HISTORY_DIR))
}

/// Keep `bytes` as the record of run `id` of project `project_id`, replacing
/// an earlier one; then keep only the newest [`RUN_RECORDS_KEPT`].
pub fn save_run_record(data: &std::path::Path, project_id: &str, id: &str, bytes: &[u8]) -> Result<(), Error> {
    if !valid_run_id(id) {
        return Err(Error::bad_request("not a run id"));
    }
    if bytes.len() > RUN_RECORD_MAX {
        return Err(Error {
            status: axum::http::StatusCode::PAYLOAD_TOO_LARGE,
            message: format!("a run record is at most {} KB", RUN_RECORD_MAX / 1024),
        });
    }
    let record: Value = serde_json::from_slice(bytes).map_err(|_| Error::bad_request("a run record is JSON"))?;
    if record.get("id").and_then(Value::as_str) != Some(id) {
        return Err(Error::bad_request("the record is not of that run"));
    }
    let dir = history_dir(data, project_id)?;
    let _turn = HISTORY_TURN.lock().unwrap_or_else(|e| e.into_inner());
    std::fs::create_dir_all(&dir).map_err(Error::internal)?;
    let target = dir.join(format!("{id}.json"));
    let part = dir.join(format!("{id}.json.part"));
    std::fs::write(&part, bytes).and_then(|_| std::fs::rename(&part, &target)).map_err(Error::internal)?;
    let mut names = record_names(&dir);
    if names.len() > RUN_RECORDS_KEPT {
        names.sort();
        for old in &names[..names.len() - RUN_RECORDS_KEPT] {
            let _ = std::fs::remove_file(dir.join(format!("{old}.json")));
        }
    }
    Ok(())
}

fn record_names(dir: &std::path::Path) -> Vec<String> {
    std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter_map(|name| name.strip_suffix(".json").map(str::to_string))
        .filter(|id| valid_run_id(id))
        .collect()
}

/// The project's run records, oldest first (at most [`RUN_RECORDS_KEPT`]).
/// A record that cannot be read is left out.
pub fn run_records(data: &std::path::Path, project_id: &str) -> Result<Vec<Value>, Error> {
    let dir = history_dir(data, project_id)?;
    let mut names = record_names(&dir);
    names.sort();
    let skip = names.len().saturating_sub(RUN_RECORDS_KEPT);
    Ok(names[skip..]
        .iter()
        .filter_map(|id| std::fs::read(dir.join(format!("{id}.json"))).ok())
        .filter_map(|bytes| serde_json::from_slice(&bytes).ok())
        .collect())
}

/// How many run records project `project_id` keeps and their bytes, for the
/// administrator's room list.
pub fn run_history_size(data: &std::path::Path, project_id: &str) -> (usize, u64) {
    let Ok(dir) = history_dir(data, project_id) else { return (0, 0) };
    record_names(&dir)
        .iter()
        .filter_map(|id| std::fs::metadata(dir.join(format!("{id}.json"))).ok())
        .fold((0, 0), |(n, bytes), m| (n + 1, bytes + m.len()))
}

// ===========================================================================
// Shared briefs
// ===========================================================================

/// A room's shared briefs (saved briefs the room's members open and reuse),
/// kept by the PLM so a room stop does not lose them: one file each,
/// `<data>/projects/<id>/briefs/<brief>.json`, beside the run history and in
/// the backup. Saved by a person, so none is ever dropped to make room: past
/// [`SHARED_BRIEFS_KEPT`] a new one is refused (saving over one is not).
pub const BRIEFS_DIR: &str = "briefs";
/// The largest shared brief the PLM keeps, in bytes.
pub const SHARED_BRIEF_MAX: usize = 512 * 1024;
/// The most shared briefs a project keeps.
pub const SHARED_BRIEFS_KEPT: usize = 500;

/// A shared brief's id: 48 hex digits, as the room makes them.
pub fn valid_brief_id(id: &str) -> bool {
    id.len() == 48 && id.bytes().all(|b| b.is_ascii_hexdigit())
}

fn briefs_dir(data: &std::path::Path, project_id: &str) -> Result<std::path::PathBuf, Error> {
    Ok(crate::project_workspaces::paths(data, project_id)?.root.join(BRIEFS_DIR))
}

fn brief_names(dir: &std::path::Path) -> Vec<String> {
    std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| e.file_name().into_string().ok())
        .filter_map(|name| name.strip_suffix(".json").map(str::to_string))
        .filter(|id| valid_brief_id(id))
        .collect()
}

/// Keep `bytes` as shared brief `id` of project `project_id`.
pub fn save_shared_brief(data: &std::path::Path, project_id: &str, id: &str, bytes: &[u8]) -> Result<(), Error> {
    if !valid_brief_id(id) {
        return Err(Error::bad_request("not a shared brief id"));
    }
    if bytes.len() > SHARED_BRIEF_MAX {
        return Err(Error {
            status: axum::http::StatusCode::PAYLOAD_TOO_LARGE,
            message: format!("a shared brief is at most {} KB", SHARED_BRIEF_MAX / 1024),
        });
    }
    let brief: Value = serde_json::from_slice(bytes).map_err(|_| Error::bad_request("a shared brief is JSON"))?;
    if brief.get("id").and_then(Value::as_str) != Some(id) {
        return Err(Error::bad_request("the brief is not that one"));
    }
    let dir = briefs_dir(data, project_id)?;
    let _turn = HISTORY_TURN.lock().unwrap_or_else(|e| e.into_inner());
    let target = dir.join(format!("{id}.json"));
    if !target.exists() && brief_names(&dir).len() >= SHARED_BRIEFS_KEPT {
        return Err(Error::bad_request(format!(
            "the project keeps at most {SHARED_BRIEFS_KEPT} shared briefs; save over one instead"
        )));
    }
    std::fs::create_dir_all(&dir).map_err(Error::internal)?;
    let part = dir.join(format!("{id}.json.part"));
    std::fs::write(&part, bytes).and_then(|_| std::fs::rename(&part, &target)).map_err(Error::internal)?;
    Ok(())
}

/// The project's shared briefs. One that cannot be read is left out.
pub fn shared_briefs(data: &std::path::Path, project_id: &str) -> Result<Vec<Value>, Error> {
    let dir = briefs_dir(data, project_id)?;
    let mut names = brief_names(&dir);
    names.sort();
    Ok(names
        .iter()
        .filter_map(|id| std::fs::read(dir.join(format!("{id}.json"))).ok())
        .filter_map(|bytes| serde_json::from_slice(&bytes).ok())
        .collect())
}

// ===========================================================================
// Canvas agents
// ===========================================================================

/// A room's canvas agents (their settings, turns and what each has seen of
/// the board), kept by the PLM as one document so a room stop does not lose
/// them: `<data>/projects/<id>/agents/canvas.json`, in the backup. The room
/// sends the whole document after each change; the newest replaces the last.
pub const AGENTS_DIR: &str = "agents";
const CANVAS_AGENTS_FILE: &str = "canvas.json";
/// The largest canvas agents document the PLM keeps, in bytes.
pub const CANVAS_AGENTS_MAX: usize = 8 * 1024 * 1024;

/// Keep `bytes` as project `project_id`'s canvas agents.
pub fn save_canvas_agents(data: &std::path::Path, project_id: &str, bytes: &[u8]) -> Result<(), Error> {
    if bytes.len() > CANVAS_AGENTS_MAX {
        return Err(Error {
            status: axum::http::StatusCode::PAYLOAD_TOO_LARGE,
            message: format!("the canvas agents are at most {} MB", CANVAS_AGENTS_MAX / (1024 * 1024)),
        });
    }
    if !serde_json::from_slice::<Value>(bytes).is_ok_and(|v| v.is_object()) {
        return Err(Error::bad_request("the canvas agents are a JSON object"));
    }
    let dir = crate::project_workspaces::paths(data, project_id)?.root.join(AGENTS_DIR);
    let _turn = HISTORY_TURN.lock().unwrap_or_else(|e| e.into_inner());
    std::fs::create_dir_all(&dir).map_err(Error::internal)?;
    let part = dir.join(format!("{CANVAS_AGENTS_FILE}.part"));
    std::fs::write(&part, bytes).and_then(|_| std::fs::rename(&part, dir.join(CANVAS_AGENTS_FILE))).map_err(Error::internal)?;
    Ok(())
}

/// The project's canvas agents, when the PLM keeps them.
pub fn canvas_agents(data: &std::path::Path, project_id: &str) -> Result<Option<Value>, Error> {
    let file = crate::project_workspaces::paths(data, project_id)?.root.join(AGENTS_DIR).join(CANVAS_AGENTS_FILE);
    match std::fs::read(&file) {
        Ok(bytes) => Ok(serde_json::from_slice(&bytes).ok()),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(Error::internal(error)),
    }
}

/// The size in bytes of the canvas agents project `project_id` keeps (0:
/// none), for the administrator's room list.
pub fn canvas_agents_size(data: &std::path::Path, project_id: &str) -> u64 {
    crate::project_workspaces::paths(data, project_id)
        .ok()
        .and_then(|p| std::fs::metadata(p.root.join(AGENTS_DIR).join(CANVAS_AGENTS_FILE)).ok())
        .map_or(0, |m| m.len())
}
