//! Load companion files from the same authorized import location and stage a
//! new PCB assembly before opening its tab.

use crate::document::{Document, Documents};
use crate::panels::kicad_import::{KicadPart, import_part};
use crate::store::ModelStore;
use brep_ecad_core::{PartSource, kicad::project};
use brep_render::{
    brep_kernel,
    engine_state::{ComponentInsert, NoticeSeverity},
};
use serde_json::{Value, json};
use std::path::Path;

#[cfg(not(target_arch = "wasm32"))]
mod child_file;

/// The project's files as the import reads them: the settings text, both
/// companions, the custom rules refusal (if any) and the child reader.
struct Sources<'a> {
    title: &'a str,
    settings: &'a str,
    schematic: String,
    pcb: String,
    rules_refusal: Option<String>,
}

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
    let read_companion = |extension| {
        let path = path.with_extension(extension);
        let name = path.to_str().ok_or("invalid KiCad companion file name")?;
        let bytes = store
            .read_external_file(name)
            .ok_or_else(|| format!("missing KiCad companion file '{name}'"))?;
        String::from_utf8(bytes).map_err(|_| format!("{name} is not UTF-8 text"))
    };
    let rules = path.with_extension("kicad_dru");
    let rules_refusal = rules
        .to_str()
        .and_then(|name| store.read_external_file(name))
        .is_some_and(|data| !data.trim_ascii().is_empty())
        .then(|| {
            format!(
                "custom KiCad design rules in '{}' are outside this import slice",
                rules.display()
            )
        });
    Ok(Sources {
        title,
        settings: std::str::from_utf8(bytes).map_err(|_| format!("{file_name} is not UTF-8 text"))?,
        schematic: read_companion("kicad_sch")?,
        pcb: read_companion("kicad_pcb")?,
        rules_refusal,
    })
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
    if let Some(refusal) = sources.rules_refusal {
        return Err(refusal);
    }
    let project = project::read_with_children(
        sources.title,
        sources.settings,
        &sources.schematic,
        &sources.pcb,
        |name| read_child(store, file_name, name),
    )?;
    let title = sources.title;
    let warnings = project.warnings.clone();
    let previous_library = brep_kernel::parts_library_map();
    brep_kernel::install_parts_library(&Default::default());
    let result = staged_assembly(docs, title, project);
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
    let mut check = project::check_with_children(
        sources.title,
        sources.settings,
        &sources.schematic,
        &sources.pcb,
        |name| read_child(store, file_name, name),
    );
    if let Some(reason) = sources.rules_refusal {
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

fn staged_assembly(
    docs: &Documents,
    title: &str,
    project: project::Project,
) -> Result<Document, String> {
    let mut recipes = Vec::with_capacity(project.parts.len());
    for part in &project.parts {
        let mut part_engine = docs.spawn_engine();
        import_part(
            &mut part_engine,
            &KicadPart {
                symbol: Some(part.symbol.clone()),
                footprint: Some(part.footprint.clone()),
                ..Default::default()
            },
        )?;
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
    })?;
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
