//! File > Open of a part the session ALREADY holds (owner, 2026-12-02): "it
//! should be as if the user clicked Open part after having that part
//! selected", with a question when the file on disk is not the session's part.
//!
//! "The same part" is the store identity in the store's own spelling
//! ([`crate::store::ModelStore::canonicalizer`]): the file's path for a local
//! file, the PLM part AND revision for a PLM document (another revision is
//! another part). A part with no file of its own cannot be named by an Open.
//! The session holds it when a tab is named by it or any open assembly holds a
//! copy with that `sourceKey`, at any depth.
//!
//! "Differs" is the part's CONTENT ([`crate::document::owned_save::source_hash`]:
//! the document without what a save stamps from its window, the thumbnail,
//! workbench and the solver's run record), never a time or a re-serialisation.
//! The same content: no question, the part opens as Open part opens it. A
//! different one asks: keep the session's part (with its edits) or take the
//! one on disk (the session's unsaved edits to that part are discarded, in
//! its tab and in every open assembly using it). Cancel opens nothing new and
//! changes nothing.
//!
//! On the PLM a part's attributes (Material, Description, the type's fields)
//! are the PLM's record, not the document's: a BOM or Properties edit is sent
//! to the server, and only on its yes does every copy of the part in the open
//! assemblies take the value. The revision's document is not rewritten by
//! that, so the copy and the revision differ in `partAttributes` alone while
//! the session holds nothing the PLM lacks. For a PLM revision that block is
//! therefore left out of "differs": the question is asked for a change to the
//! part itself (an edit in context), not for values the PLM already holds.
use super::*;
use crate::document::owned_save::source_hash;
use crate::store::{read_now, ReadNow};

pub(super) struct HeldPrompt {
    /// The store identity being opened.
    name: String,
    /// The file's document.
    disk: serde_json::Value,
    /// The session's part.
    session: serde_json::Value,
    /// Where the session shows it: the part's tab and the assemblies using it.
    holders: Vec<String>,
}

impl FileDialog {
    /// "Open part" on a part with a file: its tab if one is open, else the file
    /// opened as File > Open opens it. Entering the tab takes the session's
    /// newer state of the part (the live link), so no question is asked.
    pub fn open_part_file(&mut self, docs: &mut Documents, store: &dyn ModelStore, key: &str) {
        if let Some(index) = docs.index_of_source(key) {
            docs.activate(index);
            self.status = format!("{} is already open", model_display_name(key));
            return;
        }
        let before = docs.len();
        self.open_document(docs, store, key);
        if self.status.starts_with("open failed:") {
            docs.engine_mut().push_notice(self.status.clone());
        } else if docs.len() > before {
            docs.open_part_workbench();
        }
    }

    /// File > Open's entry: a part the session already holds is opened as
    /// "Open part" opens it, asking first when the file differs from it.
    pub(super) fn open_from_file(&mut self, docs: &mut Documents, store: &dyn ModelStore, name: &str) {
        let tab = docs.index_of_source(name);
        let holders: Vec<String> = docs.tabs_holding(name, tab.and_then(|i| docs.get(i)).map_or(u64::MAX, |d| d.id()))
            .into_iter()
            .map(|(_, title)| title)
            .collect();
        if tab.is_none() && holders.is_empty() {
            return self.open_document(docs, store, name);
        }
        let disk = match read_now(store, name) {
            ReadNow::Ready(text) => serde_json::from_str::<serde_json::Value>(&text).ok(),
            // Not readable now: nothing to compare, open as before.
            _ => None,
        };
        let session = docs.session_part_state(name);
        let (Some(disk), Some(session)) = (disk, session) else {
            return self.open_part_file(docs, store, name);
        };
        if same_part(store.plm_client().is_some(), name, &disk, &session) {
            return self.open_part_file(docs, store, name);
        }
        let mut shown: Vec<String> = tab.and_then(|i| docs.get(i)).map(|d| format!("its tab {}", d.title())).into_iter().collect();
        shown.extend(holders);
        self.held_prompt = Some(HeldPrompt { name: name.to_string(), disk, session, holders: shown });
        self.open_modal(Mode::HeldPart);
    }

    /// The keep-or-take question.
    pub(super) fn show_held_part(&mut self, ctx: &egui::Context, docs: &mut Documents, store: &dyn ModelStore) {
        let Some(prompt) = self.held_prompt.as_ref() else {
            self.open = false;
            return;
        };
        let part = model_display_name(&prompt.name);
        let holders = prompt.holders.join(", ");
        // Some(true): take the file; Some(false): keep the session's part.
        let mut choice: Option<bool> = None;
        let mut cancel = false;
        let modal = egui::Modal::new(egui::Id::new("brep-held-part")).show(ctx, |ui| {
            ui.set_width(crate::ui_kit::chrome_parts::dialog_width(ui.ctx(), 440.0));
            ui.heading(format!("{part} is already open"));
            ui.label(format!(
                "The file on disk is not the same as the {part} this session holds (in {holders}). Which one should be kept?"
            ));
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                let keep = ui.add(crate::ui_kit::Button::primary("Keep the part in this session"));
                self.hit("held:keep", &keep);
                if keep.on_hover_text("Open it with the session's edits; the file is written at the next Save").clicked() {
                    choice = Some(false);
                }
                let take = ui.add(crate::ui_kit::Button::new("Take the file on disk"));
                self.hit("held:take", &take);
                if take
                    .on_hover_text(format!("Discards the session's unsaved edits to {part}, in its tab and in every assembly using it"))
                    .clicked()
                {
                    choice = Some(true);
                }
                let button = ui.add(crate::ui_kit::Button::new("Cancel"));
                self.hit("cancel", &button);
                cancel = button.clicked();
            });
            ui.weak(format!("Taking the file discards the unsaved edits to {part} in this session (Undo in each tab brings them back)."));
        });
        if cancel || (choice.is_none() && modal.should_close()) {
            self.held_prompt = None;
            self.open = false;
            self.status = format!("{part}: open cancelled, nothing changed");
            return;
        }
        let Some(take) = choice else { return };
        let prompt = self.held_prompt.take().unwrap();
        self.open = false;
        self.apply_held_choice(docs, store, prompt, take);
    }

    fn apply_held_choice(&mut self, docs: &mut Documents, store: &dyn ModelStore, prompt: HeldPrompt, take: bool) {
        let state = if take { &prompt.disk } else { &prompt.session };
        docs.prefer_part_state(&prompt.name, state);
        self.open_part_file(docs, store, &prompt.name);
        let part = model_display_name(&prompt.name);
        self.status = if take {
            format!("{part}: took the file on disk; every open assembly using it shows it")
        } else {
            format!("{part}: kept the session's part; Save writes it to the file")
        };
        docs.engine_mut().push_notice(self.status.clone());
    }

    /// Automation: the question's state.
    pub(super) fn held_state_json(&self) -> serde_json::Value {
        match &self.held_prompt {
            Some(prompt) => serde_json::json!({"name": prompt.name, "holders": prompt.holders}),
            None => serde_json::Value::Null,
        }
    }
}

/// Whether the file's document and the session's copy are the same part
/// ("differs" above): their [`source_hash`], without the attribute record
/// when `name` is a PLM revision of a PLM store (the PLM's, see the module
/// note; the key's shape alone is not proof, a browser file can look the same).
fn same_part(plm: bool, name: &str, disk: &serde_json::Value, session: &serde_json::Value) -> bool {
    if !plm || crate::plm::uses::revision_key_in(name).is_none() {
        return source_hash(disk) == source_hash(session);
    }
    let bare = |document: &serde_json::Value| {
        let mut document = document.clone();
        if let Some(object) = document.as_object_mut() {
            object.remove(brep_render::engine_state::PART_ATTRIBUTES);
        }
        source_hash(&document)
    };
    bare(disk) == bare(session)
}

