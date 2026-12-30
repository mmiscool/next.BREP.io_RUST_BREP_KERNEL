//! An OpenSCAD import as a job for the runner: the program evaluated and
//! written as a feature history where the runner runs, so the window stays
//! alive. The runner has no store, so a file the program reads is asked for by
//! name ([`ScadImportOutcome::NeedFiles`]); the window answers and submits the
//! job again, with every answer so far. Each round answers every file the last
//! one missed, so the rounds end when no new one is named.

use std::cell::RefCell;
use std::collections::BTreeMap;

use brep_kernel::feature_pipeline::openscad_history::{openscad_history_observed, OpenScadImportOptions, OpenScadImportStep};
use brep_kernel::{evaluate_openscad, OpenScadMessageKind, OpenScadOptions, OpenScadResolver};

use crate::engine_state::now_ms;
use crate::runner::Reply;

/// A file as the program names it: `path`, written in the file `from`.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub struct ScadAsk {
    pub from: String,
    pub path: String,
}

/// The window's answer to a [`ScadAsk`]: the file's name in
/// [`ScadImportJob::files`], or why it cannot be read.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ScadAnswer {
    pub ask: ScadAsk,
    pub file: Result<String, String>,
}

/// One round of an import: the program and what is known of its files.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ScadImportJob {
    pub id: u64,
    /// The program's file, a path or a bare name.
    pub name: String,
    pub bytes: Vec<u8>,
    pub answers: Vec<ScadAnswer>,
    /// The files read, by name: one content each, however often it is named.
    pub files: BTreeMap<String, Vec<u8>>,
}

/// What an import is doing.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum ScadImportStep {
    /// Runs the program of this file.
    Running(String),
    /// Writes the feature of this name.
    Writing(String),
    /// Works out outlines.
    Joining,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ScadImportProgress {
    pub id: u64,
    pub step: ScadImportStep,
}

/// The history a program makes.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ScadHistory {
    pub features: Vec<serde_json::Value>,
    pub expressions: String,
    /// The solid it ends in, or the sketch a flat program makes.
    pub solid: Option<String>,
    pub sketch: Option<String>,
    pub warnings: Vec<String>,
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ScadImportOutcome {
    NeedFiles(Vec<ScadAsk>),
    Done(ScadHistory),
    /// Refused, with the class, the file and the line.
    Failed(String),
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ScadImportReply {
    pub id: u64,
    pub outcome: ScadImportOutcome,
}

/// Runs one round of the import. `progress` is told what it is doing, and is
/// how it learns that nobody wants the answer any more: `false` ends it at the
/// next feature or Boolean.
pub(crate) fn scad_import_reply(job: ScadImportJob, progress: &mut dyn FnMut(Reply) -> bool) -> ScadImportReply {
    let id = job.id;
    // A panic must answer too, or the window would say "importing" forever.
    // (In the browser it ends the worker, which the window is told.)
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(&job, progress)))
        .unwrap_or_else(|_| ScadImportOutcome::Failed(format!("{}: the importer failed on it (an internal error)", job.name)));
    ScadImportReply { id, outcome }
}

/// The least time between two steps told, in milliseconds: a program may make
/// thousands of features a second.
const TELL_EVERY_MS: f64 = 50.0;

fn run(job: &ScadImportJob, progress: &mut dyn FnMut(Reply) -> bool) -> ScadImportOutcome {
    let mut tell = |step| progress(Reply::ScadImportProgress(ScadImportProgress { id: job.id, step }));
    if !tell(ScadImportStep::Running(job.name.clone())) {
        return ScadImportOutcome::Failed(STOPPED.to_string());
    }
    let text = String::from_utf8_lossy(&job.bytes).into_owned();
    let files = JobFiles { job, asked: RefCell::new(Vec::new()) };
    let evaluation = evaluate_openscad(&text, &job.name, &files, &OpenScadOptions::default());
    let asked = files.asked.into_inner();
    if !asked.is_empty() {
        return ScadImportOutcome::NeedFiles(asked);
    }
    let sources: Vec<(&str, &[u8])> =
        std::iter::once((job.name.as_str(), job.bytes.as_slice())).chain(job.files.iter().map(|(name, bytes)| (name.as_str(), bytes.as_slice()))).collect();
    let mut told = now_ms();
    let import = openscad_history_observed(&evaluation, &sources, &OpenScadImportOptions::default(), |step| {
        let now = now_ms();
        if (0.0..TELL_EVERY_MS).contains(&(now - told)) {
            return true;
        }
        told = now;
        tell(match step {
            OpenScadImportStep::Writing(name) => ScadImportStep::Writing(name.to_string()),
            OpenScadImportStep::Joining => ScadImportStep::Joining,
        })
    });
    let import = match import {
        Ok(import) => import,
        Err(refusal) => {
            let place = if refusal.line > 0 { format!(" ({}, line {})", refusal.file, refusal.line) } else { String::new() };
            return ScadImportOutcome::Failed(format!("{}: {}{place}", refusal.class, refusal.message));
        }
    };
    let mut warnings: Vec<String> = evaluation
        .messages
        .iter()
        .filter(|m| m.kind == OpenScadMessageKind::Warning)
        .map(|m| format!("{}, line {}: {}", evaluation.files.get(m.file as usize).unwrap_or(&job.name), m.line, m.text))
        .collect();
    warnings.extend(import.warnings.iter().map(|w| format!("{}: {w}", job.name)));
    if import.features.is_empty() {
        // Nothing opens to show the notices in, and one of them may be why.
        let mut said = format!("{} makes nothing: no solid, and no flat shape with an area", job.name);
        warnings.iter().take(NOTICES_SAID).for_each(|w| said.push_str(&format!(". {w}")));
        if warnings.len() > NOTICES_SAID {
            said.push_str(&format!(". And {} more notices", warnings.len() - NOTICES_SAID));
        }
        return ScadImportOutcome::Failed(said);
    }
    ScadImportOutcome::Done(ScadHistory { features: import.features, expressions: import.expressions, solid: import.solid, sketch: import.sketch, warnings })
}

/// The most notices said about an import that makes nothing.
const NOTICES_SAID: usize = 5;

/// What a stopped import answers; its window is gone and nobody reads it.
const STOPPED: &str = "the import was stopped";

/// The files of a job; one it does not know is noted, to be asked for.
struct JobFiles<'a> {
    job: &'a ScadImportJob,
    asked: RefCell<Vec<ScadAsk>>,
}

impl JobFiles<'_> {
    fn read(&self, from: &str, path: &str) -> Result<(String, &[u8]), String> {
        if let Some(answer) = self.job.answers.iter().find(|a| a.ask.from == from && a.ask.path == path) {
            let name = answer.file.clone()?;
            let bytes = self.job.files.get(&name).ok_or_else(|| format!("'{name}' was not sent"))?;
            return Ok((name, bytes));
        }
        let ask = ScadAsk { from: from.to_string(), path: path.to_string() };
        let mut asked = self.asked.borrow_mut();
        if !asked.contains(&ask) {
            asked.push(ask);
        }
        Err(format!("'{path}' is not read yet"))
    }
}

impl OpenScadResolver for JobFiles<'_> {
    fn load(&self, from: &str, path: &str) -> Result<(String, String), String> {
        self.read(from, path).map(|(name, bytes)| (name, String::from_utf8_lossy(bytes).into_owned()))
    }

    fn load_data(&self, from: &str, path: &str) -> Result<(String, Vec<u8>), String> {
        self.read(from, path).map(|(name, bytes)| (name, bytes.to_vec()))
    }

    /// A font installed on this machine (none on the web).
    fn font(&self, family: &str, style: &str) -> Option<(String, Vec<u8>)> {
        installed_font(family, style)
    }
}

/// The installed font of `family` and `style` (as OpenSCAD names them, case
/// aside, a plain face by any of its names): its path and bytes.
#[cfg(not(target_arch = "wasm32"))]
fn installed_font(family: &str, style: &str) -> Option<(String, Vec<u8>)> {
    // The style as named first, then a plain face by another of its names.
    let path = installed_fonts()
        .iter()
        .filter(|(f, s, _)| f.eq_ignore_ascii_case(family) && brep_kernel::openscad::same_style(s, style))
        .min_by_key(|(_, s, _)| !s.eq_ignore_ascii_case(style))?
        .2
        .clone();
    let bytes = std::fs::read(&path).ok()?;
    Some((path.to_string_lossy().into_owned(), bytes))
}

#[cfg(target_arch = "wasm32")]
fn installed_font(_family: &str, _style: &str) -> Option<(String, Vec<u8>)> {
    None
}

/// The fonts in this machine's system and user font folders, as family,
/// style and file, read once (at the first text() an import draws).
#[cfg(not(target_arch = "wasm32"))]
fn installed_fonts() -> &'static [(String, String, std::path::PathBuf)] {
    use std::path::PathBuf;
    static FONTS: std::sync::OnceLock<Vec<(String, String, PathBuf)>> = std::sync::OnceLock::new();
    FONTS.get_or_init(|| {
        let var = |name: &str| std::env::var_os(name).map(PathBuf::from);
        let home = var("HOME").or_else(|| var("USERPROFILE")).unwrap_or_default();
        let mut folders: Vec<PathBuf> = if cfg!(target_os = "windows") {
            [var("WINDIR").map(|w| w.join("Fonts")), var("LOCALAPPDATA").map(|l| l.join("Microsoft/Windows/Fonts"))].into_iter().flatten().collect()
        } else if cfg!(target_os = "macos") {
            vec![PathBuf::from("/System/Library/Fonts"), PathBuf::from("/Library/Fonts"), home.join("Library/Fonts")]
        } else {
            let data = var("XDG_DATA_HOME").unwrap_or_else(|| home.join(".local/share"));
            vec![PathBuf::from("/usr/share/fonts"), PathBuf::from("/usr/local/share/fonts"), data.join("fonts"), home.join(".fonts")]
        };
        let mut fonts = Vec::new();
        while let Some(folder) = folders.pop() {
            let Ok(entries) = std::fs::read_dir(&folder) else { continue };
            for entry in entries.flatten() {
                let path = entry.path();
                if path.is_dir() {
                    folders.push(path);
                } else if path.extension().is_some_and(|e| e.eq_ignore_ascii_case("ttf") || e.eq_ignore_ascii_case("otf")) {
                    if let Some((family, style)) = std::fs::read(&path).ok().and_then(|b| brep_kernel::openscad::font_names(&b)) {
                        fonts.push((family, style, path));
                    }
                }
            }
        }
        fonts.sort();
        fonts
    })
}
