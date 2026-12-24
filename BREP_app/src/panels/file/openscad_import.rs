//! OpenSCAD (`.scad`) import: the program is evaluated exactly (nothing is
//! faceted) and written as a feature history, which the active document then
//! loads. A file the program includes or uses is read from beside the file
//! that names it, through the import store: the folder on the desktop; on the
//! web only the picked file is there, so a missing one fails by name.

use std::cell::RefCell;
use std::collections::BTreeMap;

use brep_render::brep_kernel::feature_pipeline::openscad_history::{openscad_history, OpenScadImportOptions};
use brep_render::brep_kernel::{evaluate_openscad, OpenScadMessageKind, OpenScadOptions, OpenScadResolver};
use brep_render::engine_state::{EngineState, NoticeSeverity};

use crate::store::ModelStore;

/// What an import did: the features it wrote, the solid it ends in, and the
/// warnings it raised.
pub(crate) struct ScadImported {
    pub features: usize,
    pub solid: Option<String>,
    pub warnings: Vec<String>,
}

/// Reads included files from `given` (by the name written in the program),
/// then through the import store, keeping each file's bytes for the import
/// record.
struct StoreFiles<'a> {
    given: &'a BTreeMap<String, String>,
    store: &'a dyn ModelStore,
    read: RefCell<Vec<(String, Vec<u8>)>>,
}

impl OpenScadResolver for StoreFiles<'_> {
    fn load(&self, from: &str, path: &str) -> Result<(String, String), String> {
        if let Some(text) = self.given.get(path) {
            self.read.borrow_mut().push((path.to_string(), text.clone().into_bytes()));
            return Ok((path.to_string(), text.clone()));
        }
        let name = beside(from, path);
        match self.store.read_optional_external_file(&name)? {
            Some(bytes) => {
                let text = String::from_utf8_lossy(&bytes).into_owned();
                self.read.borrow_mut().push((name.clone(), bytes));
                Ok((name, text))
            }
            None => Err(not_beside(from, path)),
        }
    }

    fn load_data(&self, from: &str, path: &str) -> Result<(String, Vec<u8>), String> {
        if let Some(text) = self.given.get(path) {
            self.read.borrow_mut().push((path.to_string(), text.clone().into_bytes()));
            return Ok((path.to_string(), text.clone().into_bytes()));
        }
        let name = beside(from, path);
        match self.store.read_optional_external_file(&name)? {
            Some(bytes) => {
                self.read.borrow_mut().push((name.clone(), bytes.clone()));
                Ok((name, bytes))
            }
            None => Err(not_beside(from, path)),
        }
    }
}

fn not_beside(from: &str, path: &str) -> String {
    format!("'{path}' is not beside '{from}' (on the web only the imported file itself is available: inline it, or import on the desktop)")
}

/// `path` as written in the file `from`: an absolute path as it is, anything
/// else in `from`'s folder.
fn beside(from: &str, path: &str) -> String {
    if path.starts_with('/') || path.starts_with('\\') || path.get(1..3) == Some(":\\") || path.get(1..3) == Some(":/") {
        return path.to_string();
    }
    match from.rfind(['/', '\\']) {
        Some(at) => format!("{}/{path}", &from[..at]),
        None => path.to_string(),
    }
}

/// Import the program `bytes` (the file `name`, a path or a bare name) into
/// `state`, its history after what the document already holds. Warnings become notices;
/// a refusal is an error naming its class, file and line.
pub(crate) fn import_scad(
    state: &mut EngineState,
    store: &dyn ModelStore,
    name: &str,
    bytes: &[u8],
    given: &BTreeMap<String, String>,
) -> Result<ScadImported, String> {
    let text = String::from_utf8_lossy(bytes).into_owned();
    let files = StoreFiles { given, store, read: RefCell::new(Vec::new()) };
    let evaluation = evaluate_openscad(&text, name, &files, &OpenScadOptions::default());
    let mut read = files.read.into_inner();
    read.insert(0, (name.to_string(), bytes.to_vec()));
    let sources: Vec<(&str, &[u8])> = read.iter().map(|(f, b)| (f.as_str(), b.as_slice())).collect();
    let import = openscad_history(&evaluation, &sources, &OpenScadImportOptions::default()).map_err(|refusal| {
        let place = if refusal.line > 0 { format!(" ({}, line {})", refusal.file, refusal.line) } else { String::new() };
        format!("{}: {}{place}", refusal.class, refusal.message)
    })?;
    if import.features.is_empty() {
        return Err(format!("{name} makes no solid"));
    }
    // After what the document already holds (a new part's datum).
    let mut request = state.history_request_value();
    let mut features = request["features"].as_array().cloned().unwrap_or_default();
    features.extend(import.features.iter().cloned());
    let expressions = [request["expressions"].as_str().unwrap_or_default(), import.expressions.as_str()]
        .into_iter()
        .filter(|e| !e.trim().is_empty())
        .collect::<Vec<_>>()
        .join("\n");
    request["features"] = serde_json::Value::Array(features);
    request["expressions"] = serde_json::Value::String(expressions);
    state.load_model_and_fit(&request.to_string())?;
    let mut warnings: Vec<String> = evaluation
        .messages
        .iter()
        .filter(|m| m.kind == OpenScadMessageKind::Warning)
        .map(|m| format!("{}, line {}: {}", evaluation.files.get(m.file as usize).map(String::as_str).unwrap_or(name), m.line, m.text))
        .collect();
    warnings.extend(import.warnings.iter().map(|w| format!("{name}: {w}")));
    for warning in &warnings {
        state.push_notice_as(NoticeSeverity::Warning, warning.clone());
    }
    Ok(ScadImported { features: import.features.len(), solid: import.solid.clone(), warnings })
}

