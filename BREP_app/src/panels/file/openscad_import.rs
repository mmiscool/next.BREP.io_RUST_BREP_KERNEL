//! OpenSCAD (`.scad`) import: the program is evaluated exactly (nothing is
//! faceted) and written as a feature history, which its own new tab then
//! loads. That work runs on the tab's runner (`brep_render::scad_import`);
//! here its files are read and its result is put into the document, once it is
//! all there. Closing the tab ends the import, and so does Cancel, which
//! closes it.
//!
//! A file the program includes or uses is read from beside the file that names
//! it, through the import store: the folder on the desktop; on the web only
//! the picked file is there, so a missing one fails by name.

use std::collections::BTreeMap;

use brep_render::engine_state::EngineState;
use brep_render::scad_import::{ScadAnswer, ScadAsk, ScadHistory, ScadImportOutcome};

use super::{browse_store, import_document_name, FileDialog, Purpose};
use crate::document::Documents;
use crate::document_class::DocumentClass;
use crate::store::ModelStore;

/// What an import did: the features it wrote, the solid it ends in or the
/// sketch a flat program makes, and the warnings it raised.
#[derive(Debug)]
pub(crate) struct ScadImported {
    pub features: usize,
    pub solid: Option<String>,
    pub sketch: Option<String>,
    pub warnings: Vec<String>,
}

/// An import under way.
pub(super) struct ScadImport {
    /// The tab it goes to.
    owner: u64,
    /// The tab shown before it, shown again when the import comes to nothing.
    before: u64,
    /// The user's work in the tab when it was opened ([`worked`]).
    untouched: (u64, String),
    /// The program's file, a path or a bare name.
    name: String,
    bytes: Vec<u8>,
    /// Files given with the program, by the name written in it.
    given: BTreeMap<String, String>,
    answers: Vec<ScadAnswer>,
    files: BTreeMap<String, Vec<u8>>,
    /// Whether an automation command waits for the result.
    waited: bool,
}

impl ScadImport {
    /// Reads what the program asks for: from `given`, then from beside the
    /// file that names it. A file already read is not read again.
    fn answer(&mut self, asks: Vec<ScadAsk>, store: &dyn ModelStore) {
        for ask in asks {
            let (name, content) = match self.given.get(&ask.path) {
                Some(text) => (ask.path.clone(), Ok(Some(text.clone().into_bytes()))),
                None => {
                    let name = beside(&ask.from, &ask.path);
                    let content = if self.files.contains_key(&name) { Ok(None) } else { store.read_optional_external_file(&name).and_then(|read| read.map(Some).ok_or_else(|| not_beside(&ask.from, &ask.path))) };
                    (name, content)
                }
            };
            let file = content.map(|read| {
                if let Some(bytes) = read {
                    self.files.insert(name.clone(), bytes);
                }
                name
            });
            self.answers.push(ScadAnswer { ask, file });
        }
    }

    fn submit(&self, engine: &mut EngineState) {
        engine.submit_scad_import(&self.name, &self.bytes, &self.answers, &self.files);
    }
}

impl FileDialog {
    /// Starts the import of the program `bytes` (the file `name`) into a new
    /// tab named after it, and answers that tab's id. `given` holds files it
    /// includes by name; the rest are read from beside it. With `waited`, how
    /// it ends is kept for [`Self::take_scad_result`].
    pub(crate) fn start_scad_import(&mut self, docs: &mut Documents, store: &dyn ModelStore, name: &str, bytes: Vec<u8>, given: &BTreeMap<String, String>, waited: bool) -> u64 {
        self.cancel_pending_step_import(docs.engine_mut());
        let before = docs.active_id();
        self.new_document(docs, DocumentClass::Normal);
        docs.active_mut().set_label(Some(import_document_name(name)));
        let owner = docs.active_id();
        let import = ScadImport { owner, before, untouched: worked(docs.engine()), name: name.to_string(), bytes, given: given.clone(), answers: Vec::new(), files: BTreeMap::new(), waited };
        import.submit(docs.engine_mut());
        self.status = format!("importing {name}");
        self.scad_imports.push(import);
        self.poll_scad_imports(docs, store);
        owner
    }

    /// How the import into tab `owner` ended, once it has.
    pub(crate) fn take_scad_result(&mut self, owner: u64) -> Option<Result<ScadImported, String>> {
        let at = self.scad_results.iter().position(|(id, _)| *id == owner)?;
        Some(self.scad_results.remove(at).1)
    }

    /// Cancel: the import into tab `owner` ends and its tab goes.
    pub(crate) fn cancel_scad_import(&mut self, docs: &mut Documents, owner: u64) {
        if let Some(at) = self.scad_imports.iter().position(|import| import.owner == owner) {
            let import = self.scad_imports.remove(at);
            let why = format!("the import of {} was cancelled", import.name);
            leave_tab(docs, &import);
            self.scad_ended(import, Err(why));
        }
    }

    /// Takes each import one step on: its files read, or its result put into
    /// its tab. An import whose tab was closed is over.
    pub(super) fn poll_scad_imports(&mut self, docs: &mut Documents, store: &dyn ModelStore) {
        for mut import in std::mem::take(&mut self.scad_imports) {
            let result = loop {
                let Some(index) = docs.index_of_id(import.owner) else {
                    break Some(Err(format!("the import of {} was cancelled: its tab was closed", import.name)));
                };
                let engine = &mut docs.iter_mut().nth(index).expect("the tab found above").engine;
                match engine.take_scad_import() {
                    Some(ScadImportOutcome::NeedFiles(asks)) => {
                        import.answer(asks, browse_store(Purpose::Imports, store));
                        import.submit(engine);
                    }
                    Some(ScadImportOutcome::Done(history)) => break Some(docs.land_in(index, |engine| put_in(engine, &import.name, history)).map_err(|e| format!("import failed: {e}"))),
                    Some(ScadImportOutcome::Failed(why)) => break Some(Err(format!("import failed: {why}"))),
                    None if engine.scad_import_pending() => break None,
                    None => break Some(Err(format!("the import of {} was cancelled: its tab shows another document", import.name))),
                }
            };
            match result {
                None => self.scad_imports.push(import),
                Some(result) => {
                    if let Err(why) = result.as_ref().map_err(String::as_str) {
                        if why.starts_with("import failed") {
                            leave_tab(docs, &import);
                            docs.engine_mut().push_notice(why);
                        }
                    }
                    self.scad_ended(import, result);
                }
            }
        }
    }

    fn scad_ended(&mut self, import: ScadImport, result: Result<ScadImported, String>) {
        self.status = match &result {
            Ok(done) => super::scad_status(&import.name, done),
            Err(why) => why.clone(),
        };
        if import.waited {
            self.scad_results.push((import.owner, result));
        }
    }
}

/// What moves when the user works in a document, and not when a rebuild lands.
fn worked(engine: &EngineState) -> (u64, String) {
    (engine.history.edit_serial(), engine.metadata.to_json_string())
}

/// Closes the import's tab, and shows the one before it if it was shown. A
/// tab the user has worked in or saved meanwhile stays, without the import.
fn leave_tab(docs: &mut Documents, import: &ScadImport) {
    let Some(index) = docs.index_of_id(import.owner) else { return };
    let Some(doc) = docs.get_mut(index) else { return };
    doc.engine.forget_scad_import();
    if worked(&doc.engine) != import.untouched || doc.name().is_some() {
        return;
    }
    let shown = docs.active_index() == index;
    docs.close(index);
    if let (true, Some(before)) = (shown, docs.index_of_id(import.before)) {
        docs.activate(before);
    }
}

/// Puts the imported history into the document, after what it already holds
/// (a new part's datum), as one undo step. Its warnings are kept as the import's
/// report.
fn put_in(state: &mut EngineState, name: &str, import: ScadHistory) -> Result<ScadImported, String> {
    let notice = import.features.iter().find_map(large_sketch_notice);
    let count = import.features.len();
    state.add_imported_history(import.features, &import.expressions)?;
    state.report_import(super::base_name(name), None, import.warnings.clone());
    if import.sketch.is_some() {
        state.push_notice(format!("{} is flat. It was imported as a sketch; extrude it to make a part.", super::base_name(name)));
        if let Some(notice) = notice {
            state.push_notice(notice);
        }
    }
    Ok(ScadImported { features: count, solid: import.solid, sketch: import.sketch, warnings: import.warnings })
}

fn not_beside(from: &str, path: &str) -> String {
    format!("'{path}' is not beside '{from}' (on the web only the imported file itself is available: inline it, or import on the desktop)")
}

/// `path` as written in the file `from`: an absolute path as it is, anything
/// else in `from`'s folder. One file has one name, however it is written: a
/// program that includes itself is known by it.
fn beside(from: &str, path: &str) -> String {
    let absolute = path.starts_with('/') || path.starts_with('\\') || path.get(1..3) == Some(":\\") || path.get(1..3) == Some(":/");
    match from.rfind(['/', '\\']) {
        Some(at) if !absolute => tidy(&format!("{}/{path}", &from[..at])),
        _ => tidy(path),
    }
}

/// `path` without its `.` and `..` steps, as far as it names the folders.
fn tidy(path: &str) -> String {
    let name = |part: &str| part.trim_end_matches(['/', '\\']).to_string();
    let mut parts: Vec<&str> = Vec::new();
    for part in path.split_inclusive(['/', '\\']) {
        match (name(part).as_str(), parts.last().map(|last| name(last))) {
            (".", _) => {}
            // Above the root is the root.
            ("..", Some(last)) if last.is_empty() || last.ends_with(':') => {}
            ("..", Some(last)) if last != ".." => {
                parts.pop();
            }
            _ => parts.push(part),
        }
    }
    parts.concat()
}

/// Above this many points one step of a drag in the sketch takes about half a
/// second or more, most of it drawing (0.26 s at 1536 points, 0.37 s at 2000,
/// 1.0 s at 6144, drawn without a graphics card), and an extrusion several.
const SLOW_SKETCH_POINTS: usize = 3000;

/// What a sketch feature with very many points is told at its import.
fn large_sketch_notice(feature: &serde_json::Value) -> Option<String> {
    let sketch = &feature["persistentData"]["sketch"];
    let count = |of: &str| sketch[of].as_array().map_or(0, Vec::len);
    (count("points") > SLOW_SKETCH_POINTS)
        .then(|| format!("This sketch has {} curves. Dragging in it, and extruding it, can be slow.", count("geometries")))
}

