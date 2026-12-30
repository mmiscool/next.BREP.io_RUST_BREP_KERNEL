//! THE FILE IS THE PART; THE COPY IN THE ASSEMBLY IS A CACHE (owner,
//! 2026-12-02): "Parts embedded in an assembly are written to disk on open if
//! the parts do not already exist." and "Opening an assembly should cause it to
//! try and read the individual part from the storage location and only use the
//! cached version in the assembly if that file dose not exist in the storage
//! location."
//!
//! THE RULES, in one place (the owner may adjust them, agreed
//! with the integrator 2026-12-02):
//!
//! 1. READ FROM THE FILE. On opening an assembly every part (at every depth) is
//!    read from its file; when the file's part differs from the cache, the
//!    assembly shows the file's and a notice names the parts (no dialog). The
//!    tab opens clean; the cache in the assembly's file is refreshed by its
//!    next Save, and until then each open reads the files again. No "which is newer"
//!    test and no question.
//! 2. THE CACHE ONLY WHEN THE FILE DOES NOT EXIST, and then the file is written
//!    from it: a part with no file of its own (no `sourceKey`) gets
//!    `<part name>.nbrep` beside the assembly, through the store (a local
//!    folder, or the browser's own storage), the name the assembly's Save
//!    already gives it ([`super::owned_save::new_part_key`]); a linked part
//!    whose file is gone is written back at its own key when that key is in
//!    the assembly's folder, and otherwise (another machine's path, the
//!    browser's `/models/…`, a drive not mounted) is given a file beside the
//!    assembly as a part with none is: an open never makes folders. Every copy with the
//!    same content shares the one file. Opened again before the assembly is
//!    saved, the part is found by its stamp (rule 7).
//! 3. NEVER OVERWRITE ON OPEN. A file of the chosen name that is not this
//!    part's (no [`STAMP`] of this entry and not the same content) is left
//!    alone; the part gets the next free name. A file that EXISTS but cannot
//!    be read or parsed is not a missing file: the cache is used so the
//!    assembly opens, a warning names the part and why, and the file is not
//!    touched.
//! 4. AN EDIT A SAVE COULD NOT WRITE (the assembly marks it in its
//!    `unsavedEdits` block) is not dropped on reopen: that part keeps the cache
//!    and a notice says so (the owner's ruling on this case is pending).
//! 5. NOTHING IS WRITTEN on open when the assembly cannot keep the link: an
//!    untitled or imported assembly (no file), or one opened read-only. Parts
//!    are still read from their files. A part left without a file is opened
//!    alone through the embedded link ([`super::open_part`]) and Save reports it.
//! 6. A PLM-stored assembly is left as before: no PLM items are made on open
//!    (that would create numbered server objects just by viewing), and its
//!    revisions keep the PLM's own outdated / superseded checks.
//! 7. A part file written here carries [`STAMP`] (`{assembly, part, snapshot}`):
//!    a reopen of an assembly that was never saved (so no link was stored)
//!    recognises its own file and reads the part from it (rule 1).
use super::owned_save::{new_part_key, source_hash, unsaved_edits};
use crate::panels::parts_library::document_signature;
use crate::store::{read_now, ModelStore, ReadNow};
use serde_json::Value;

/// The top-level block a part file written on open carries:
/// `{assembly, part, snapshot}` — the assembly's store identity, the
/// part-name chain (`sub/part`), and the cache's [`content_hash`] when the file
/// was written.
pub const STAMP: &str = "embeddedFrom";

/// What the open did, for its notice and the automation readback.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct OnOpen {
    /// `(part chain, file key)` written now from the cache.
    pub written: Vec<(String, String)>,
    /// `(part chain, file key)` of an embedded part's own earlier file, linked.
    pub linked: Vec<(String, String)>,
    /// `(part chain, file key)` whose file differed from the cache: the
    /// assembly shows the file's part.
    pub taken: Vec<(String, String)>,
    /// `(part chain, why)` shown from the cache although a file exists.
    pub cached: Vec<(String, String)>,
    /// `(part chain, why)` left without a file.
    pub left: Vec<(String, String)>,
    /// What taking a file's part changed on a board, sheet or harness that
    /// places it (the library refresh's own notes, as Update Components gives
    /// them), each led by the part chain.
    pub notes: Vec<String>,
}

impl OnOpen {
    pub fn is_empty(&self) -> bool {
        self.written.is_empty() && self.linked.is_empty() && self.taken.is_empty() && self.cached.is_empty() && self.left.is_empty()
    }

    /// The document changed (links, a file's part taken).
    pub fn changed(&self) -> bool {
        !(self.written.is_empty() && self.linked.is_empty() && self.taken.is_empty())
    }

    /// A warning, not a note: something is shown from the cache or has no file.
    pub fn warns(&self) -> bool {
        !(self.cached.is_empty() && self.left.is_empty() && self.notes.is_empty())
    }

    /// One line a person can act on.
    pub fn summary(&self) -> String {
        let names = |list: &[(String, String)]| {
            list.iter().map(|(part, key)| format!("{part} ({})", crate::store::model_display_name(key))).collect::<Vec<_>>().join(", ")
        };
        let mut lines = Vec::new();
        if !self.taken.is_empty() {
            lines.push(format!("parts read from their files, which differ from the copies this assembly held: {}", names(&self.taken)));
        }
        if !self.written.is_empty() {
            lines.push(format!("part files written for parts that had none: {}", names(&self.written)));
        }
        if !self.linked.is_empty() {
            lines.push(format!("parts linked to their files again: {}", names(&self.linked)));
        }
        for (part, why) in &self.cached {
            lines.push(format!("{part} shown from the copy in the assembly: {why}"));
        }
        for (part, why) in &self.left {
            lines.push(format!("{part} has no file of its own: {why}"));
        }
        lines.extend(self.notes.iter().cloned());
        if self.changed() {
            lines.push("the assembly file is brought up to date at its next save".into());
        }
        lines.join("; ")
    }

    pub fn to_json(&self) -> Value {
        let pairs = |list: &[(String, String)]| list.iter().map(|(a, b)| serde_json::json!([a, b])).collect::<Vec<_>>();
        serde_json::json!({
            "written": pairs(&self.written),
            "linked": pairs(&self.linked),
            "taken": pairs(&self.taken),
            "cached": pairs(&self.cached),
            "left": pairs(&self.left),
            "notes": self.notes,
        })
    }
}

/// A part document's content hash without the stamp (the stamp is about the
/// file, not the part).
pub fn content_hash(document: &Value) -> u64 {
    match document.as_object() {
        Some(object) if object.contains_key(STAMP) => {
            let mut bare = object.clone();
            bare.shift_remove(STAMP);
            source_hash(&Value::Object(bare))
        }
        _ => source_hash(document),
    }
}

/// What reading a part's file gave.
enum Read {
    Part(String, Value),
    Absent,
    /// Exists, but not readable now (still loading, unparsable): why.
    Unusable(String),
}

fn read_part(store: &dyn ModelStore, key: &str) -> Read {
    match read_now(store, key) {
        ReadNow::Ready(text) => match serde_json::from_str::<Value>(&text) {
            Ok(value) if value.is_object() => Read::Part(text, value),
            Ok(_) => Read::Unusable("its file is not a part document".into()),
            Err(error) => Read::Unusable(format!("its file cannot be read ({error})")),
        },
        ReadNow::Loading => Read::Unusable("its file is still loading".into()),
        ReadNow::Absent => Read::Absent,
    }
}

struct Pass<'a> {
    store: &'a dyn ModelStore,
    assembly: &'a str,
    /// Links can be kept (rule 5).
    writable: bool,
    /// Keys the assembly marks as holding an edit not written (rule 4).
    unsaved: std::collections::BTreeMap<String, String>,
    /// Names given in this pass (so two parts do not take one free name).
    taken_names: Vec<String>,
    /// One file per distinct cache content: (content hash, key, text).
    by_content: Vec<(u64, String, String)>,
    report: OnOpen,
}

/// Rules 1-7 for the assembly `assembly` (its store identity), opened from
/// `document`: every part is read from its file into `document`, and a part
/// with no file gets one from the cache. `writable`: the assembly can keep the
/// links (rule 5); `plm`: a PLM store (rule 6).
pub fn on_open(store: &dyn ModelStore, assembly: &str, document: &mut Value, writable: bool, plm: bool) -> OnOpen {
    if plm || !document["partsLibrary"].as_object().is_some_and(|l| !l.is_empty()) {
        return OnOpen::default();
    }
    let mut pass = Pass {
        store,
        assembly,
        writable: writable && !assembly.is_empty(),
        unsaved: unsaved_edits(document),
        taken_names: Vec::new(),
        by_content: Vec::new(),
        report: OnOpen::default(),
    };
    pass.walk(document, &mut Vec::new());
    pass.report
}

/// Stamp `new` on the components of `owner`'s sheets (its `diagram` and `pcb`
/// blocks) placed from library entry `name` that carry its `old` signature:
/// the entry is the same part signed again, now that it has a file. A
/// component of the same part already stamped with another signature (one
/// placed before the part last changed) keeps it and stays out of date, and a
/// component placed through a sub-assembly (an occurrence chain, `ACOMP9:ACOMP1`)
/// belongs to that sub-assembly's entry, not this one, as `update_components`
/// judges them.
fn restamp(owner: &mut Value, name: &str, old: &str, new: &str) {
    for block in [brep_render::history::DIAGRAM, brep_render::history::PCB] {
        let Some(components) = owner.get_mut(block).and_then(|sheet| sheet.get_mut("components")).and_then(Value::as_array_mut) else {
            continue;
        };
        for part in components.iter_mut().filter_map(|component| component.get_mut("part")) {
            let ours = part.get("key").and_then(Value::as_str) == Some(name)
                && !part.get("instance").and_then(Value::as_str).is_some_and(|chain| chain.contains(':'))
                && part.get("signature").and_then(Value::as_str) == Some(old);
            if ours {
                part["signature"] = Value::String(new.to_owned());
            }
        }
    }
}

/// What [`Pass::linked`] found for a linked part.
enum Linked {
    /// The cache stays (the same part, a kept edit, a file that cannot be read).
    Keep,
    /// The file's part replaces the cache.
    Take(Value),
    /// No file to read or write back: given one as a part with none is.
    NoFile,
}

impl Pass<'_> {
    /// Every entry of `owner`: read from its file first (so a sub-assembly's
    /// own parts are the file's), then its own entries, then — a part with no
    /// file — its file written from the finished cache.
    fn walk(&mut self, owner: &mut Value, names: &mut Vec<String>) {
        let keys: Vec<String> = match owner.get("partsLibrary").and_then(Value::as_object) {
            Some(entries) => entries.keys().cloned().collect(),
            None => return,
        };
        for name in keys {
            let Some(entry) = owner["partsLibrary"].get_mut(&name).filter(|e| e.is_object() && e["document"].is_object()) else { continue };
            names.push(name.clone());
            let chain = names.join("/");
            let key = entry["sourceKey"].as_str().unwrap_or("").to_string();
            let signed = entry.get("sourceSignature").and_then(Value::as_str).map(str::to_owned);
            // Whether the part went in through the library refresh, which
            // brings the placed components along itself.
            let mut refreshed = false;
            let mut found = if key.is_empty() { Linked::NoFile } else { Linked::Keep };
            if !key.is_empty() && !key.starts_with('@') {
                found = self.linked(entry, &chain, &key);
            }
            match found {
                // The file's part, its own parts walked first, goes in through
                // the library refresh Update Components uses: a board's or
                // sheet's placed components and the harness follow it there.
                Linked::Take(mut file) => {
                    self.walk(&mut file, names);
                    refreshed = true;
                    match crate::panels::parts_library::refresh_library_entry_value(owner, &name, file) {
                        Ok(notes) => self.report.notes.extend(notes.into_iter().map(|note| format!("{chain}: {note}"))),
                        Err(error) => {
                            self.report.taken.retain(|(part, _)| part != &chain);
                            self.report.cached.push((chain.clone(), format!("its file could not be taken in: {error}")));
                        }
                    }
                }
                Linked::Keep | Linked::NoFile => {
                    let entry = &mut owner["partsLibrary"][&name];
                    if let Some(child) = entry.get_mut("document") {
                        self.walk(child, names);
                    }
                    if matches!(found, Linked::NoFile) {
                        // Its stamped file, edited since: in through the same
                        // refresh as a taken linked part, so placements follow.
                        if let Some(file) = self.embedded(entry, &chain, names.last().map(String::as_str).unwrap_or("part")) {
                            let linked = owner["partsLibrary"][&name].get("sourceKey").is_some();
                            let signature = owner["partsLibrary"][&name].get("sourceSignature").cloned();
                            refreshed = true;
                            match crate::panels::parts_library::refresh_library_entry_value(owner, &name, file) {
                                Ok(notes) => self.report.notes.extend(notes.into_iter().map(|note| format!("{chain}: {note}"))),
                                Err(error) => {
                                    self.report.taken.retain(|(part, _)| part != &chain);
                                    self.report.cached.push((chain.clone(), format!("its file could not be taken in: {error}")));
                                }
                            }
                            // No link kept (a read-only assembly): the entry's
                            // signature stays what it was.
                            if !linked {
                                if let Some(entry) = owner["partsLibrary"][&name].as_object_mut() {
                                    match signature {
                                        Some(signature) => entry.insert("sourceSignature".into(), signature),
                                        None => entry.remove("sourceSignature"),
                                    };
                                }
                            }
                        }
                    }
                }
            }
            // The same part given a file, or its missing file written back: the
            // entry is signed with the file now, so the components placed from
            // it are stamped to match. Left at the old signature, every one of
            // them read as out of date against its own unchanged part (a
            // 740-part KiCad import, all 740 on every open).
            let resigned = owner["partsLibrary"][&name].get("sourceSignature").and_then(Value::as_str).map(str::to_owned);
            if let (false, Some(old), Some(new)) = (refreshed, signed, resigned) {
                if new != old {
                    restamp(owner, &name, &old, &new);
                }
            }
            names.pop();
        }
    }

    /// A part with a `sourceKey` (rules 1, 2, 3, 4): keep the cache, take the
    /// file's part, or ([`Linked::NoFile`]) its file is gone from a folder other
    /// than the assembly's, so it is given a file as a part with none is.
    fn linked(&mut self, entry: &mut Value, chain: &str, key: &str) -> Linked {
        match read_part(self.store, key) {
            Read::Part(_, file) => {
                if content_hash(&file) == content_hash(&entry["document"]) {
                    return Linked::Keep;
                }
                if let Some(why) = self.unsaved.get(key) {
                    let why = if why.is_empty() { "its last save could not write the file".to_string() } else { why.clone() };
                    self.report.cached.push((chain.into(), format!("{why}; the edit is kept, Save writes it")));
                    return Linked::Keep;
                }
                self.report.taken.push((chain.into(), key.into()));
                Linked::Take(file)
            }
            Read::Absent => {
                // Written back at its key only in the assembly's own folder: a
                // key elsewhere (another machine's path, the browser's
                // `/models/…`, an unmounted drive) would make folders wherever
                // it points.
                let canon = self.store.canonicalizer();
                let folder = |name: &str| canon(name).rsplit_once(['/', '\\']).map(|(dir, _)| dir.to_string()).unwrap_or_default();
                let beside = !self.assembly.is_empty() && folder(key) == folder(self.assembly);
                if !beside {
                    return Linked::NoFile;
                }
                if !self.writable {
                    self.report.left.push((chain.into(), format!("its file {} is missing and the assembly cannot keep a new one", crate::store::model_display_name(key))));
                    return Linked::Keep;
                }
                let text = part_text(&entry["document"]);
                match self.store.write(key, &text) {
                    Ok(()) => {
                        entry["sourceSignature"] = Value::String(document_signature(&text));
                        self.report.written.push((chain.into(), key.into()));
                    }
                    Err(error) => self.report.left.push((chain.into(), format!("its missing file could not be written: {error}"))),
                }
                Linked::Keep
            }
            Read::Unusable(why) => {
                self.report.cached.push((chain.into(), format!("{why}; the file is left as it is")));
                Linked::Keep
            }
        }
    }

    /// A part with no file of its own (rules 2, 3, 5, 7).
    /// Returns the file's part when it differs from the cache: the caller
    /// puts it in through the library refresh (the link, when kept, is set here).
    fn embedded(&mut self, entry: &mut Value, chain: &str, part: &str) -> Option<Value> {
        let hash = content_hash(&entry["document"]);
        // The hash an older version left in the file, of the copy as it is saved here.
        let older = super::owned_save::stored_hash(&entry["document"]);
        if let Some((_, key, text)) = self.by_content.iter().find(|(h, ..)| *h == hash).cloned() {
            let file: Option<Value> = serde_json::from_str(&text).ok();
            if let Some(file) = file.filter(|file| content_hash(file) != hash) {
                link(entry, &key, &text, None);
                return Some(file);
            }
            link(entry, &key, &text, serde_json::from_str(&text).ok());
            return None;
        }
        // This entry's own file from an earlier open (its stamp), or a file of
        // the same content: the part is read from it.
        let mut candidates = Vec::new();
        for _ in 0..8 {
            let key = candidate(self.store, self.assembly, part, &mut candidates);
            match read_part(self.store, &key) {
                Read::Absent => break,
                Read::Unusable(_) => continue,
                Read::Part(text, file) => {
                    let differs = content_hash(&file) != hash;
                    // Written by an open of this assembly for this copy, or for
                    // another copy of the very same content (the copies that
                    // shared it then share it again, edited or not).
                    let ours = !self.assembly.is_empty()
                        && file[STAMP]["assembly"].as_str() == Some(self.assembly)
                        && (file[STAMP]["part"].as_str() == Some(chain)
                            || [hash, older].iter().any(|hash| file[STAMP]["snapshot"].as_str() == Some(format!("{hash:016x}").as_str())));
                    if ours || content_hash(&file) == hash {
                        if !self.writable {
                            // Read from it all the same (rule 1); no link kept.
                            if differs {
                                self.report.taken.push((chain.into(), key));
                                return Some(file);
                            }
                            return None;
                        }
                        self.taken_names.push(key.clone());
                        self.by_content.push((hash, key.clone(), text.clone()));
                        if differs {
                            self.report.taken.push((chain.into(), key.clone()));
                            link(entry, &key, &text, None);
                            return Some(file);
                        }
                        self.report.linked.push((chain.into(), key.clone()));
                        link(entry, &key, &text, Some(file));
                        return None;
                    }
                }
            }
        }
        if !self.writable {
            self.report.left.push((chain.into(), "the assembly has no file it can keep a link in".into()));
            return None;
        }
        let key = new_part_key(self.store, self.assembly, part, &mut self.taken_names);
        if key.is_empty() {
            self.report.left.push((chain.into(), "no free file name beside the assembly".into()));
            return None;
        }
        let mut stamped = entry["document"].clone();
        if let Some(object) = stamped.as_object_mut() {
            object.insert(STAMP.into(), serde_json::json!({"assembly": self.assembly, "part": chain, "snapshot": format!("{hash:016x}")}));
        }
        let text = stamped.to_string();
        match self.store.write(&key, &text) {
            Ok(()) => {
                link(entry, &key, &text, Some(stamped));
                self.by_content.push((hash, key.clone(), text));
                self.report.written.push((chain.into(), key));
            }
            Err(error) => self.report.left.push((chain.into(), format!("{} could not be written: {error}", crate::store::model_display_name(&key)))),
        }
        None
    }
}

fn part_text(document: &Value) -> String {
    match document.as_object() {
        Some(object) if object.contains_key(super::owned_save::INSERTED_COPIES_BLOCK) => {
            let mut object = object.clone();
            object.shift_remove(super::owned_save::INSERTED_COPIES_BLOCK);
            Value::Object(object).to_string()
        }
        _ => document.to_string(),
    }
}

/// The candidate names in [`new_part_key`]'s order, existing ones included:
/// the n-th call answers the n-th candidate.
fn candidate(store: &dyn ModelStore, assembly: &str, part: &str, seen: &mut Vec<String>) -> String {
    let stem = crate::panels::file::sanitize_file_stem(part);
    let owner = crate::panels::file::sanitize_file_stem(&crate::store::model_display_name(assembly));
    let name = match seen.len() {
        0 => format!("{stem}.nbrep"),
        1 => format!("{owner}-{stem}.nbrep"),
        n => format!("{owner}-{stem}-{n}.nbrep"),
    };
    let key = store.sibling_of(assembly, &name).unwrap_or(name);
    seen.push(key.clone());
    key
}

/// Point `entry` at the file `key` (whose text is `text`); `document`: the
/// part to hold from now on (the file's), else the cache stays.
fn link(entry: &mut Value, key: &str, text: &str, document: Option<Value>) {
    entry["sourceKey"] = Value::String(key.to_string());
    entry["sourceSignature"] = Value::String(document_signature(text));
    if let Some(document) = document {
        let rebuild = !brep_render::brep_kernel::same_build(&entry["document"], &document);
        entry["document"] = document;
        if rebuild {
            entry["snapshot"] = Value::String(String::new());
        }
    }
}

