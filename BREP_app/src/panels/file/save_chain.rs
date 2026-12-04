//! SAVE BOTH (owner, 2026-12-02): "Saving should save changes in both the
//! assembly and the part it self. In cases where both parts are not writable it
//! should save the ones it is able to."
//!
//! A plain Save in a PART's tab, when open assemblies use that part, saves the
//! part and then each of those assemblies, one after the other, through the
//! same Save each would get from its own tab (its questions included). Each
//! assembly takes the part's newer state as it is entered (the live link), so
//! what it writes is the part as saved. A part with no file of its own
//! ([`crate::document::open_part`]) is saved by saving its assembly, whose Save
//! gives the part a file of its own; the part's tab then becomes that file's.
//!
//! Nothing stops the chain: a document that cannot be written (read-only, a
//! PLM revision this user may not save, a write that failed, an assembly with
//! no file yet) is named with the reason and stays marked modified, and the
//! others are saved. The status line and a notice list what was saved and
//! what was not; it never reads as a plain success when something is left.
//! The tab the Save was pressed in is active again at the end.
//!
//! Not on the PLM: a part tab that is a PLM revision saves that revision
//! alone. An assembly's copy of a PLM part is a cache of the revision
//! (integrator ruling 2026-10-21, [`crate::plm::cached_copies`]): the parents
//! that place it are not rewritten, and each open of a parent takes the
//! revision in again. Writing the parent there would change a controlled item
//! the user did not save (verify_plm_bom_save: "Save must target the
//! component").
//!
//! A Save in an ASSEMBLY tab already writes every changed part it holds
//! ([`crate::document::owned_save`]), and a Work part edited in place saves
//! through its assembly, so neither needs the chain.
use super::*;

pub(super) struct SaveChain {
    /// The tab the Save was pressed in.
    origin: u64,
    /// Documents still to save, in order.
    queue: Vec<u64>,
    /// The document whose Save is running (its questions may be up).
    current: Option<(u64, String)>,
    /// An embedded part's tab, to adopt its new file when its assembly saved.
    embedded: Option<u64>,
    saved: Vec<String>,
    unsaved: Vec<String>,
}

impl FileDialog {
    /// Start the chain for a plain Save in the active tab, when it is a part
    /// open assemblies use. `false`: an ordinary Save.
    pub(super) fn begin_save_chain(&mut self, docs: &mut Documents, store: &dyn ModelStore) -> bool {
        let _ = store;
        if self.save_chain.is_some() {
            return false;
        }
        let origin = docs.active_id();
        if docs.active().name().and_then(crate::plm::uses::revision_key_in).is_some() {
            return false;
        }
        let assemblies: Vec<u64> = docs.assemblies_of_part(origin).into_iter().map(|(id, _)| id).collect();
        let embedded = docs.embedded_link(origin).is_some();
        if assemblies.is_empty() && !embedded {
            return false;
        }
        docs.publish_active();
        let mut queue = Vec::new();
        if !embedded {
            queue.push(origin);
        }
        queue.extend(assemblies);
        self.save_chain = Some(SaveChain {
            origin,
            queue,
            current: None,
            embedded: embedded.then_some(origin),
            saved: Vec::new(),
            unsaved: Vec::new(),
        });
        if embedded && docs.embedded_link(origin).is_some_and(|(assembly, _)| docs.index_of_id(assembly).is_none()) {
            let chain = self.save_chain.as_mut().unwrap();
            chain.unsaved.push(format!(
                "{} NOT saved: it has no file of its own and the assembly holding it is closed",
                docs.active().title()
            ));
        }
        true
    }

    /// Whether a Save's own work is still running (a question up, a read, a
    /// checkout or a new revision in flight).
    fn save_in_flight(&self) -> bool {
        self.open
            || self.owned_loading.is_some()
            || self.owned_promoting.is_some()
            || self.owned_top.is_some()
            || !self.owned_checkouts.is_empty()
            || self.owned_revisions.is_some()
            || self.owned_followup.is_some()
    }

    /// One step of the chain per frame, while no Save of it is in flight.
    pub(super) fn pump_save_chain(&mut self, docs: &mut Documents, store: &dyn ModelStore) {
        if self.save_chain.is_none() || self.save_in_flight() {
            return;
        }
        let mut chain = self.save_chain.take().unwrap();
        // The last Save finished: did it write the document?
        if let Some((id, title)) = chain.current.take() {
            match docs.iter().find(|d| d.id() == id) {
                Some(doc) if !doc.is_dirty() => chain.saved.push(title),
                Some(_) => chain.unsaved.push(format!("{title} NOT saved: {}", reason_of(&self.status))),
                None => chain.unsaved.push(format!("{title} NOT saved: its tab was closed")),
            }
        }
        while let Some(id) = (!chain.queue.is_empty()).then(|| chain.queue.remove(0)) {
            let Some(index) = docs.index_of_id(id) else { continue };
            docs.activate(index);
            if docs.active_id() != id {
                chain.unsaved.push(format!("{} NOT saved: could not switch to it", docs.get(index).map_or(String::new(), |d| d.title())));
                continue;
            }
            let doc = docs.active();
            let title = doc.title();
            if !doc.is_dirty() && id != chain.origin {
                continue; // nothing of the part changed in it
            }
            let Some(name) = doc.name().map(str::to_string) else {
                chain.unsaved.push(format!("{title} NOT saved: it has no file yet; open its tab and Save it with a name"));
                continue;
            };
            if let crate::document::Access::ReadOnly { reason } = doc.access() {
                chain.unsaved.push(format!("{title} NOT saved: {reason}"));
                continue;
            }
            chain.current = Some((id, title));
            self.status.clear();
            let _ = self.save_to(docs, store, name);
            self.save_chain = Some(chain);
            return;
        }
        // Done.
        if let Some(part) = chain.embedded {
            match docs.adopt_promoted(part) {
                Some(key) => chain.saved.push(format!("{} (the part's new file)", model_display_name(&key))),
                None if chain.unsaved.is_empty() => chain.unsaved.push(
                    "the part NOT saved to a file of its own: its assembly's Save did not give it one".to_string(),
                ),
                None => {}
            }
        }
        if let Some(index) = docs.index_of_id(chain.origin) {
            docs.activate(index);
        }
        let mut lines = Vec::new();
        if !chain.saved.is_empty() {
            lines.push(format!("saved {}", chain.saved.join(", ")));
        }
        lines.extend(chain.unsaved.iter().cloned());
        self.status = lines.join("; ");
        let severity = if chain.unsaved.is_empty() {
            brep_render::engine_state::NoticeSeverity::Info
        } else {
            brep_render::engine_state::NoticeSeverity::Warning
        };
        docs.engine_mut().push_notice_as(severity, format!("Save: {}", self.status));
        self.chain_report = Some(serde_json::json!({"saved": chain.saved, "unsaved": chain.unsaved}));
    }

    /// Automation: the last chain's report, and whether one is running.
    pub(super) fn save_chain_json(&self) -> serde_json::Value {
        serde_json::json!({
            "running": self.save_chain.is_some(),
            "last": self.chain_report.clone().unwrap_or(serde_json::Value::Null),
        })
    }
}

/// The reason a Save left on the status line, without its own lead-in.
fn reason_of(status: &str) -> String {
    let status = status.trim();
    if status.is_empty() {
        return "the save did not complete".into();
    }
    status
        .strip_prefix("save failed: ")
        .unwrap_or(status)
        .to_string()
}
