//! OPEN PART (owner, 2026-12-02): "Open part" shows the selected part ALONE
//! in a tab of its own, in its own frame; nothing of the assembly is drawn
//! there. "Make Work Part" ([`super::work_part`]) is the in-context edit.
//!
//! A part with a file of its own (a local file or a PLM revision) opens as
//! that file's tab, the way File > Open opens it, and the LIVE LINK
//! ([`super::live_link`]) keeps the tab and every assembly using it one part:
//! the assembly's newer copy is taken when the tab is entered, and the tab's
//! edits reach every assembly holding it when that assembly is entered. That
//! open goes through the shell (`FileDialog::open_document`), which reads the
//! store; this module only says which kind of part the occurrence places
//! ([`Documents::open_part_source`]).
//!
//! A part with NO file of its own (embedded: it exists only inside the
//! assembly's `partsLibrary`) opens here, from the assembly's copy, as an
//! untitled tab labelled `<part> (in <assembly>)`. It has no source key for
//! the live link to carry, so it keeps an `EmbeddedLink` to its entry in
//! that assembly instead, with the same rules: leaving the part tab queues its
//! state for the assembly, entering the assembly takes it (every copy of the
//! part's entry, one undo step, the assembly re-runs and its mates re-solve),
//! and entering the part tab takes an in-context edit the assembly made since.
//! Only the active tab can change anything, so the two never hold two
//! different edits at once.
//!
//! Saving such a tab saves the ASSEMBLY, whose Save gives every part with no
//! file a file of its own beside it (owner, 2026-10-21, [`super::owned_save`]);
//! the part tab then becomes that file's tab ([`Documents::adopt_promoted`]).
use super::owned_save::source_hash;
use super::{Document, Documents};
use serde_json::Value;
use std::collections::HashMap;

/// An embedded part's tab, linked to its entry in one assembly tab.
#[derive(Clone, Debug)]
pub(super) struct EmbeddedLink {
    /// The assembly tab's id.
    pub assembly: u64,
    /// The part-name chain to the entry (`[sub-assembly, part]` for a part
    /// inside a sub-assembly).
    pub names: Vec<String>,
    /// The part tab's state when it last published or pulled.
    seen: u64,
    /// The assembly copy's state when the link last read or wrote it.
    assembly_seen: u64,
}

/// Every embedded part tab's link, by part tab id, and the part states
/// waiting for their assembly to be entered.
#[derive(Default)]
pub(super) struct EmbeddedLinks {
    links: HashMap<u64, EmbeddedLink>,
    /// assembly tab id -> (part tab id, part document) to take on entry.
    pending: HashMap<u64, Vec<(u64, Value)>>,
}

/// What an occurrence places, for "Open part".
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum OpenPartSource {
    /// A part with a file of its own: open that file (`FileDialog::open_document`).
    File(String),
    /// A part with no file of its own: [`Documents::open_embedded_part`].
    Embedded,
}

fn entry_document(document: &Value, names: &[String]) -> Option<Value> {
    super::work_part::entry_at(document, names).map(|entry| entry["document"].clone()).filter(Value::is_object)
}

/// A part that names no workbench opens in Modeling (an assembly part in
/// Assembly), not in the workbench the assembly tab was in: the same rule
/// Make Work Part uses.
fn set_part_workbench(engine: &mut brep_render::engine_state::EngineState, part: &Value) {
    if part["workbench"].as_str().is_none() {
        let is_assembly = part["features"].as_array().is_some_and(|features| {
            features.iter().any(|f| matches!(f["type"].as_str(), Some("ACOMP" | "ASSEMBLY COMPONENT")))
        });
        engine.settings.workbench = if is_assembly { "assembly" } else { "modeling" }.into();
    }
}

impl Documents {
    /// The active tab was just opened by "Open part": give it the part's own
    /// workbench (`set_part_workbench`).
    pub fn open_part_workbench(&mut self) {
        let engine = &mut self.open[self.active].engine;
        let document = engine.history_request_value();
        set_part_workbench(engine, &document);
    }

    /// What "Open part" opens for the occurrence `component_path` (any depth)
    /// of the active tab's assembly.
    pub fn open_part_source(&self, component_path: &str) -> Result<OpenPartSource, String> {
        let root = self.tab_engine();
        let document = root.history_request_value();
        let (_, _, source, _) = super::work_part::resolve_occurrence(root, &document, component_path)?;
        Ok(match source {
            Some(key) => OpenPartSource::File(key),
            None => OpenPartSource::Embedded,
        })
    }

    /// Open the part placed at `component_path` alone in a tab of its own,
    /// from the assembly's copy (or go to the tab already showing it): the
    /// part's own document, its own frame, no assembly around it. For a part
    /// with no file of its own, or whose file is missing (the shell decides);
    /// its assembly's Save gives it the file. The tab's index.
    pub fn open_embedded_part(&mut self, component_path: &str) -> Result<usize, String> {
        if self.work_part.is_some() {
            // The in-place session's edits go into the assembly first, so the
            // tab opened from it shows them.
            self.finish_work_part()?;
        }
        let assembly = self.active_id();
        let root = &self.open[self.active].engine;
        let document = root.history_request_value();
        let (_, names, _, part) = super::work_part::resolve_occurrence(root, &document, component_path)?;
        self.open_linked_definition(assembly, names, part, false)
    }

    /// Open a manufacturing definition owned by the assembly, without
    /// placing another occurrence in its product structure.
    pub fn open_prepared_part(&mut self, name: &str) -> Result<usize, String> {
        self.finish_work_part()?;
        let assembly = self.active_id();
        if !self.tab_engine().prepared_parts().iter().any(|part| part == name) {
            return Err(format!("No prepared part '{name}' in this assembly"));
        }
        let names = vec![name.to_owned()];
        let document = self.tab_engine().history_request_value();
        let part = entry_document(&document, &names).ok_or("Prepared part document is unavailable")?;
        self.open_linked_definition(assembly, names, part, true)
    }

    fn open_linked_definition(&mut self, assembly: u64, names: Vec<String>, part: Value, preparation_owner_available: bool) -> Result<usize, String> {
        let existing = self.embedded.links.iter().find(|(_, link)| link.assembly == assembly && link.names == names).map(|(id, _)| *id);
        if let Some(id) = existing {
            if let Some(index) = self.index_of_id(id) {
                self.activate(index);
                return Ok(index);
            }
        }
        let mut engine = self.spawn_engine();
        engine.load_model_and_fit(&part.to_string())?;
        engine.set_preparation_owner_available(preparation_owner_available);
        set_part_workbench(&mut engine, &part);
        let mut doc = Document::new(engine);
        let part_name = names.last().cloned().unwrap_or_default();
        doc.set_label(Some(format!("{part_name} (in {})", self.open[self.active].title())));
        // Clean as the assembly holds it: an unsaved change the assembly
        // carries is the assembly's dirty state, and this tab's own edits
        // make it dirty from here.
        doc.mark_clean();
        let hash = source_hash(&part);
        let id = doc.id();
        self.embedded.links.insert(id, EmbeddedLink { assembly, names, seen: hash, assembly_seen: hash });
        Ok(self.open_document(doc))
    }

    /// The embedded link of tab `id`: `(assembly tab id, part-name chain)`.
    pub fn embedded_link(&self, id: u64) -> Option<(u64, Vec<String>)> {
        self.embedded.links.get(&id).map(|link| (link.assembly, link.names.clone()))
    }

    /// Leaving tab `index`: an embedded part tab whose state moved since it
    /// last synced queues that state for its assembly.
    pub(super) fn publish_embedded(&mut self, index: usize) {
        let Some(doc) = self.open.get(index) else { return };
        let id = doc.id();
        let Some(link) = self.embedded.links.get_mut(&id) else { return };
        let current = doc.engine.history_request_value();
        let hash = source_hash(&current);
        if hash == link.seen {
            return;
        }
        link.seen = hash;
        let queue = self.embedded.pending.entry(link.assembly).or_default();
        queue.retain(|(part, _)| *part != id);
        queue.push((id, current));
    }

    /// Entering tab `index`: an assembly takes the part states queued for it;
    /// an embedded part tab takes the assembly's newer copy.
    pub(super) fn pull_embedded(&mut self, index: usize) {
        let Some(doc) = self.open.get(index) else { return };
        let id = doc.id();
        if let Some(queue) = self.embedded.pending.remove(&id) {
            let mut document = doc.engine.history_request_value();
            let mut notes = Vec::new();
            let mut changed = false;
            let mut taken = Vec::new();
            for (part, state) in queue {
                let Some(names) = self.embedded.links.get(&part).map(|l| l.names.clone()) else { continue };
                match super::work_part::refresh_parts(&mut document, &names, None, &state, &mut notes) {
                    Ok(moved) => {
                        changed |= moved;
                        taken.push((part, names));
                    }
                    Err(error) => notes.push(format!("'{}' not updated: {error}", names.last().cloned().unwrap_or_default())),
                }
            }
            let engine = &mut self.open[index].engine;
            if changed {
                if let Err(error) = engine.edit_document_json(&document.to_string()) {
                    engine.push_notice(format!("Linked documents: could not take the part's newer state: {error}"));
                }
            }
            for note in notes {
                engine.push_notice(format!("Linked documents: {note}"));
            }
            let after = self.open[index].engine.history_request_value();
            for (part, names) in taken {
                if let (Some(link), Some(copy)) = (self.embedded.links.get_mut(&part), entry_document(&after, &names)) {
                    link.assembly_seen = source_hash(&copy);
                }
            }
        }
        let Some(link) = self.embedded.links.get(&id).cloned() else { return };
        if self.embedded.pending.get(&link.assembly).is_some_and(|q| q.iter().any(|(part, _)| *part == id)) {
            return; // the assembly has not taken this tab's newer state yet
        }
        let Some(assembly) = self.open.iter().find(|d| d.id() == link.assembly) else { return };
        let Some(copy) = entry_document(&assembly.engine.history_request_value(), &link.names) else { return };
        let hash = source_hash(&copy);
        if hash == link.assembly_seen {
            return;
        }
        let engine = &mut self.open[index].engine;
        if source_hash(&engine.history_request_value()) != hash {
            if let Err(error) = engine.edit_document_json(&copy.to_string()) {
                engine.push_notice(format!("Linked documents: could not take the assembly's newer state: {error}"));
                return;
            }
        }
        let link = self.embedded.links.get_mut(&id).unwrap();
        link.assembly_seen = hash;
        link.seen = hash;
    }

    /// Forget a closed tab's link (and what it queued).
    pub(super) fn forget_embedded(&mut self, id: u64) {
        self.embedded.links.remove(&id);
        for queue in self.embedded.pending.values_mut() {
            queue.retain(|(part, _)| *part != id);
        }
        self.embedded.pending.remove(&id);
        for tab in &mut self.open {
            if self.embedded.links.get(&tab.id()).is_some_and(|link| link.assembly == id) {
                tab.engine.set_preparation_owner_available(false);
            }
        }
        self.embedded.links.retain(|_, link| link.assembly != id);
    }

    /// After the assembly of embedded part tab `part` was saved: when its Save
    /// gave the part a file of its own, the tab becomes that file's tab
    /// (named by it, clean, linked through the live link from now on). The
    /// file's key, or `None` when the part still has no file.
    pub fn adopt_promoted(&mut self, part: u64) -> Option<String> {
        let link = self.embedded.links.get(&part)?.clone();
        let assembly = self.open.iter().find(|d| d.id() == link.assembly)?;
        let document = assembly.engine.history_request_value();
        let entry = super::work_part::entry_at(&document, &link.names)?;
        let key = entry["sourceKey"].as_str().filter(|k| super::owned_save::writable(k))?.to_string();
        let copy = entry["document"].clone();
        let index = self.index_of_id(part)?;
        let doc = &mut self.open[index];
        if source_hash(&doc.engine.history_request_value()) != source_hash(&copy) {
            return None; // edited again since: stays linked, still owed
        }
        doc.set_name(Some(key.clone()));
        doc.set_label(None);
        doc.mark_clean();
        // This part still resolves its manufacturing source through this
        // assembly after promotion. Keep one owner link and one write-back.
        if !brep_render::brep_kernel::feature_pipeline::links::preparations::is_prepared_part(&copy) {
            self.embedded.links.remove(&part);
        }
        self.forget_published();
        Some(key)
    }

    /// The open assembly tabs (not `except`) whose documents place a copy of
    /// tab `part`'s part: the linked source's holders, or the embedded part's
    /// assembly. `(tab id, title)`.
    pub fn assemblies_of_part(&self, part: u64) -> Vec<(u64, String)> {
        if let Some(link) = self.embedded.links.get(&part) {
            return self
                .open
                .iter()
                .filter(|d| d.id() == link.assembly)
                .map(|d| (d.id(), d.title()))
                .collect();
        }
        let Some(name) = self.open.iter().find(|d| d.id() == part).and_then(|d| d.name().map(str::to_string)) else {
            return Vec::new();
        };
        self.tabs_holding(&name, part)
    }
}

