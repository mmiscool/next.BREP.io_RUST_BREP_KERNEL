//! Load companion files from the same authorized import location and stage a
//! new PCB assembly before opening its tab.

use crate::document::{Document, Documents};
use crate::panels::kicad_import::{
    DiskFiles, KicadFiles, KicadLibrary, KicadPart, ModelFile, StepSource, attach_model, import_part, parse_step,
};
use crate::store::ModelStore;
use brep_ecad_core::{PartSource, board::Model, kicad::project};
use brep_render::{
    brep_kernel,
    engine_state::{ComponentInsert, NoticeSeverity},
};
use serde_json::{Value, json};
use std::path::Path;

#[cfg(not(target_arch = "wasm32"))]
mod child_file;

/// The project's files as the import reads them: the settings text, the
/// schematic, the board and the optional custom design rules. The settings
/// and the schematic are absent for a board opened alone.
struct Sources<'a> {
    title: &'a str,
    settings: Option<String>,
    schematic: Option<String>,
    pcb: String,
    rules: Result<Option<String>, String>,
}

/// The files beside the chosen `.kicad_pro` or `.kicad_pcb`. A project opens
/// whole when its project file and schematic are both there; a board with
/// either missing opens alone, with a sheet drawn from it.
fn sources<'a>(
    store: &dyn ModelStore,
    file_name: &'a str,
    bytes: &'a [u8],
) -> Result<Sources<'a>, String> {
    let path = Path::new(file_name);
    let title = path
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or("invalid KiCad project name")?;
    let text = |name: &str, bytes: Vec<u8>| String::from_utf8(bytes).map_err(|_| format!("{name} is not UTF-8 text"));
    let companion = |extension| -> Result<Option<String>, String> {
        let path = path.with_extension(extension);
        let name = path.to_str().ok_or("invalid KiCad companion file name")?;
        store.read_optional_external_file(name)?.map(|bytes| text(name, bytes)).transpose()
    };
    let chosen = text(file_name, bytes.to_vec())?;
    let (settings, pcb) = if path.extension().is_some_and(|extension| extension == "kicad_pcb") {
        (companion("kicad_pro")?, chosen)
    } else {
        let pcb_path = path.with_extension("kicad_pcb");
        let pcb_name = pcb_path.to_str().ok_or("invalid KiCad companion file name")?;
        (Some(chosen), companion("kicad_pcb")?.ok_or_else(|| format!("missing KiCad companion file '{pcb_name}'"))?)
    };
    let schematic = companion("kicad_sch")?.filter(|_| settings.is_some());
    Ok(Sources {
        title,
        settings,
        schematic,
        pcb,
        rules: companion("kicad_dru"),
    })
}

/// The project's own folder, where KiCad resolves `${KIPRJMOD}` and a
/// relative model path. None in the web build, which reads no folder.
fn project_folder(store: &dyn ModelStore, file_name: &str) -> Option<String> {
    if cfg!(target_arch = "wasm32") {
        return None;
    }
    let path = Path::new(file_name);
    let project = if path.is_absolute() || path.components().count() > 1 {
        path.to_owned()
    } else {
        Path::new(&store.browser_location()).join(path)
    };
    // Absolute, so a model path that names the folder is not joined to it again.
    let project = std::path::absolute(&project).unwrap_or(project);
    project.parent().map(|dir| dir.to_string_lossy().into_owned())
}

/// Child sheets come from the project's own folder.
fn read_child(
    store: &dyn ModelStore,
    file_name: &str,
    name: &str,
) -> Result<project::ChildSchematic, String> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        let path = Path::new(file_name);
        let project = if path.is_absolute() || path.components().count() > 1 {
            path.to_owned()
        } else {
            Path::new(&store.browser_location()).join(path)
        };
        child_file::read(&project, name)
    }
    #[cfg(target_arch = "wasm32")]
    {
        let _ = (store, file_name);
        Err(format!("Child schematic '{name}' requires a local project directory"))
    }
}

pub(super) fn open(
    docs: &mut Documents,
    store: &dyn ModelStore,
    file_name: &str,
    bytes: &[u8],
) -> Result<(), String> {
    let sources = sources(store, file_name, bytes)?;
    let rules = sources.rules?;
    let project = match (&sources.settings, &sources.schematic) {
        (Some(settings), Some(schematic)) => project::read_with_rules_and_children(
            sources.title,
            settings,
            schematic,
            &sources.pcb,
            rules.as_deref(),
            |name| read_child(store, file_name, name),
        ),
        (settings, _) => project::read_board_only(sources.title, settings.as_deref(), &sources.pcb, rules.as_deref()),
    }?;
    let title = sources.title;
    let mut warnings = project.warnings.clone();
    let library = KicadLibrary::load(store, &|name| std::env::var(name).ok(), &DiskFiles);
    let folder = project_folder(store, file_name);
    let previous_library = brep_kernel::parts_library_map();
    brep_kernel::install_parts_library(&Default::default());
    let result = staged_assembly(docs, title, project, folder.as_deref(), &library, &DiskFiles, &mut warnings);
    brep_kernel::install_parts_library(&previous_library);
    docs.open_document(result?);
    for warning in warnings {
        docs.engine_mut()
            .push_notice_as(NoticeSeverity::Warning, format!("{file_name}: {warning}"));
    }
    Ok(())
}

/// Every refusal the import of this project would meet, in one pass, without
/// opening anything: the same files, read by the same rules.
pub(crate) fn check(
    store: &dyn ModelStore,
    file_name: &str,
    bytes: &[u8],
) -> Result<project::Check, String> {
    let sources = sources(store, file_name, bytes)?;
    let rules = sources.rules;
    let read_rules = rules.as_ref().ok().and_then(Option::as_deref);
    let mut check = match (&sources.settings, &sources.schematic) {
        (Some(settings), Some(schematic)) => project::check_with_rules_and_children(
            sources.title,
            settings,
            schematic,
            &sources.pcb,
            read_rules,
            |name| read_child(store, file_name, name),
        ),
        (settings, _) => project::check_board_only(sources.title, settings.as_deref(), &sources.pcb, read_rules),
    };
    if let Err(reason) = rules {
        check.refusals.insert(
            0,
            project::Refusal {
                file: format!("{}.kicad_dru", sources.title),
                item: "rules".into(),
                reason,
            },
        );
    }
    Ok(check)
}

/// Each part's 3D model, as KiCad finds it: `${KIPRJMOD}` and a relative path
/// in the project's folder, KiCad's model variables in the KiCad library's
/// models folder. Each file is read and parsed once. A model that cannot be
/// found or read leaves its part without one, named with its path in one
/// counted warning.
fn project_parts(
    project: &project::Project,
    folder: Option<&str>,
    library: &KicadLibrary,
    files: &dyn KicadFiles,
    warnings: &mut Vec<String>,
) -> Vec<KicadPart> {
    let mut parsed: std::collections::HashMap<String, Result<ModelFile, String>> = Default::default();
    // The model path, the reason, and the parts left without it.
    let mut unread: std::collections::BTreeMap<(String, String), Vec<String>> = Default::default();
    let parts = project
        .parts
        .iter()
        .map(|part| {
            let mut kicad = KicadPart {
                symbol: Some(part.symbol.clone()),
                footprint: Some(part.footprint.clone()),
                // A model path resolves from the project's folder, as from
                // the folder of a footprint file in a library.
                footprint_file: folder.map(|dir| format!("{dir}/{}", part.reference)),
                ..Default::default()
            };
            let Some(model) = part.footprint.model.clone() else {
                return kicad;
            };
            // A model inside the board file is read from it, by the web build
            // too; the parse is shared by its checksum, as names can repeat.
            let mut key = None;
            if model.path.starts_with(project::models::EMBEDDED_PREFIX) {
                key = embedded_model(&mut kicad, project, &model);
            } else if folder.is_none() {
                kicad.notes.push("this build reads no project folder, so the model is not read".into());
            } else {
                attach_model(&mut kicad, library, files);
            }
            if let Some(step) = kicad.step.take() {
                let outcome = parsed
                    .entry(key.unwrap_or_else(|| step.step_file.clone()))
                    .or_insert_with(|| parse_step(&step))
                    .clone()
                    .map(|mut file| {
                        file.model = model.clone();
                        file
                    });
                kicad.settle_model(outcome);
            }
            if kicad.model.is_none() {
                let reason = kicad.notes.last().cloned().unwrap_or_default();
                unread.entry((model.path, reason)).or_default().push(part.reference.clone());
            }
            kicad
        })
        .collect();
    if !unread.is_empty() {
        let count: usize = unread.values().map(Vec::len).sum();
        let listed: Vec<String> = unread
            .into_iter()
            .map(|((path, reason), mut references)| {
                references.sort_by(|a, b| brep_ecad_core::footprint::natural_cmp(a, b));
                format!("'{path}' ({}): {reason}", references.join(", "))
            })
            .collect();
        warnings.push(format!(
            "{count} KiCad footprints' 3D models could not be read, so those parts import without a model: {}",
            listed.join("; ")
        ));
    }
    parts
}

/// Read a footprint's model from the file it keeps inside the board file,
/// ready to parse; the key its parse is shared under, or a note why not.
fn embedded_model(part: &mut KicadPart, project: &project::Project, model: &Model) -> Option<String> {
    let footprint = part.footprint.as_ref().expect("a footprint to follow");
    let Some(file) = model.embedded_file(&footprint.embedded).cloned() else {
        part.notes.push("the footprint does not hold the file it names; the part imports without a model".into());
        return None;
    };
    if !file.name.to_ascii_lowercase().ends_with(".step") && !file.name.to_ascii_lowercase().ends_with(".stp") {
        part.notes.push(format!(
            "the footprint keeps only '{}' inside the board file, and BREP reads STEP models, so the part imports without a model",
            file.name
        ));
        return None;
    }
    let stored = project.embedded_files();
    let text = stored
        .binary_search_by(|d| d.checksum.cmp(&file.checksum))
        .map_err(|_| "its data is not in the board file".to_owned())
        .and_then(|n| project::models::decode(&stored[n].data))
        .and_then(|bytes| String::from_utf8(bytes).map_err(|_| "it is not a text STEP file".to_owned()));
    match text {
        Ok(text) => {
            part.step = Some(StepSource {
                model: model.clone(),
                step_file: format!("{}{}", project::models::EMBEDDED_PREFIX, file.name),
                text,
            });
            Some(file.checksum)
        }
        Err(error) => {
            part.notes.push(format!("the embedded model '{}' could not be read: {error}; the part imports without a model", file.name));
            None
        }
    }
}

fn staged_assembly(
    docs: &Documents,
    title: &str,
    project: project::Project,
    folder: Option<&str>,
    library: &KicadLibrary,
    files: &dyn KicadFiles,
    warnings: &mut Vec<String>,
) -> Result<Document, String> {
    let mut recipes = Vec::with_capacity(project.parts.len());
    for part in project_parts(&project, folder, library, files, warnings) {
        let mut part_engine = docs.spawn_engine();
        import_part(&mut part_engine, &part)?;
        recipes.push(part_engine.history.request_json());
    }
    let mut recipes = recipes.into_iter();
    let mut engine = docs.spawn_engine();
    let schematic = project.bind(|part| {
        let recipe = recipes.next().ok_or("missing staged KiCad part recipe")?;
        let signature = crate::plm::content_hash(recipe.as_bytes());
        let source_key = format!("kicad-project:{signature}");
        let id = engine.insert_component(ComponentInsert::New {
            name: &part.reference,
            source_key: &source_key,
            source_signature: &signature,
            document_json: &recipe,
        })?;
        let key = engine
            .component_info(&id)
            .ok_or_else(|| format!("missing inserted component {id}"))?
            .part_name;
        Ok((
            id,
            PartSource {
                key,
                signature,
                instance: None,
            },
        ))
    }, warnings)?;
    let mut model: Value =
        serde_json::from_str(&engine.history.request_json()).map_err(|e| e.to_string())?;
    for placement in &schematic.board.placements {
        let component = schematic
            .components
            .iter()
            .find(|c| c.id == placement.component)
            .ok_or("PCB placement has no schematic component")?;
        let id = component
            .part
            .as_ref()
            .and_then(|p| p.instance.as_deref())
            .ok_or("PCB placement has no assembly occurrence")?;
        let feature = model["features"]
            .as_array_mut()
            .and_then(|features| features.iter_mut().find(|f| f["inputParams"]["id"] == id))
            .ok_or_else(|| format!("missing assembly occurrence {id}"))?;
        feature["inputParams"]["bom"]["Reference_Designator"] = json!(component.reference);
        feature["inputParams"]["transform"] = crate::panels::ecad_parts::board_transform(placement, &schematic.board);
    }
    model["pcb"] = schematic.to_value()?;
    model["workbench"] = json!("pcb");
    engine.load_model_and_fit(&model.to_string())?;
    let mut doc = Document::recovered(engine, None);
    doc.set_label(Some(title.to_owned()));
    Ok(doc)
}

/// Generic extensions enter the import lane only after their content identifies
/// a project. Unrelated JSON files and archives keep their existing routing.
pub(super) fn identify(kind: super::ImportKind, bytes: &[u8]) -> Option<super::ImportKind> {
    use super::ImportKind;
    match kind {
        ImportKind::ProjectJson => {
            let value: Value = serde_json::from_slice(bytes).ok()?;
            (value["head"].get("docType").is_some() && value["shape"].is_array())
                .then_some(ImportKind::EasyEdaStandard)
        }
        ImportKind::ProjectZip => {
            let entries = brep_ecad_core::fabrication::zip_entries(bytes);
            if entries
                .iter()
                .any(|(name, _)| name.ends_with(".esch") || name.ends_with(".epcb"))
            {
                return Some(ImportKind::EasyEdaPro);
            }
            let source = |prefix: &str| {
                entries.iter().any(|(name, _)| {
                    let name = name.rsplit('/').next().unwrap_or(name);
                    name.starts_with(prefix) && name.ends_with(".json")
                })
            };
            (source("SCH_") && source("PCB_")).then_some(ImportKind::EasyEdaStandard)
        }
        _ => None,
    }
}

