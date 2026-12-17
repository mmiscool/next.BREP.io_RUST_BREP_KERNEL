//! Packaging and atomic desktop publication for the checked KiCad project.

pub(crate) use brep_ecad_core::kicad::project_export::Edition;
use brep_render::engine_state::EngineState;
use std::collections::{BTreeMap, BTreeSet};

pub(crate) type Files = BTreeMap<String, String>;

pub(crate) fn prepare(
    engine: &EngineState,
    name: Option<&str>,
    edition: Edition,
) -> Result<Files, String> {
    let document = super::fabrication_export::board_document(engine)?;
    let name = name.unwrap_or(&document.title);
    let stem = name.strip_suffix(".nbrep").unwrap_or(name);
    let mut occurrences: BTreeSet<_> = engine.component_ids().into_iter().collect();
    for part in &document.components {
        let occurrence = part
            .part
            .as_ref()
            .and_then(|source| source.instance.as_deref());
        if !occurrence.is_some_and(|occurrence| occurrences.remove(occurrence)) {
            return Err(format!(
                "{} needs its live assembly occurrence in the PCB document",
                part.reference
            ));
        }
    }
    if let Some(id) = occurrences.first() {
        return Err(format!(
            "Assembly occurrence '{id}' has no PCB schematic part"
        ));
    }
    brep_ecad_core::kicad::project_export::write_edition(stem, &document, edition)
}

pub(crate) fn archive(files: &Files) -> Vec<u8> {
    brep_ecad_core::fabrication::zip(
        files
            .iter()
            .map(|(file, text)| (file.as_str(), text.as_bytes())),
    )
}

pub(crate) const fn directory_supported() -> bool {
    cfg!(any(target_os = "linux", target_os = "macos", windows))
}

#[cfg(not(target_arch = "wasm32"))]
pub(crate) mod local {
    use super::Files;
    use std::fs;
    use std::io::{self, Write};
    use std::path::{Component, Path, PathBuf};

    pub(crate) fn directory(parent: &Path, name: &str, files: &Files) -> Result<String, String> {
        let target = target(parent, name)?;
        let mut stage = Stage::new(target.parent().unwrap())?;
        for (name, data) in files {
            let relative = Path::new(name);
            if name.is_empty()
                || relative
                    .components()
                    .any(|part| !matches!(part, Component::Normal(_)))
            {
                return Err(format!("Invalid KiCad project member '{name}'"));
            }
            write(&stage.path.join(relative), data.as_bytes())
                .map_err(|error| format!("Write KiCad project member '{name}': {error}"))?;
        }
        publish(&stage.path, &target)?;
        stage.published = true;
        Ok(target.to_string_lossy().into_owned())
    }

    pub(crate) fn zip(parent: &Path, name: &str, bytes: &[u8]) -> Result<String, String> {
        let target = target(parent, name)?;
        let stage = Stage::new(target.parent().unwrap())?;
        let file = stage.path.join("project.zip");
        write(&file, bytes).map_err(|error| format!("Write KiCad project archive: {error}"))?;
        if super::directory_supported() {
            publish(&file, &target)?;
        } else {
            fs::hard_link(&file, &target).map_err(|error| publish_error(&target, error))?;
        }
        Ok(target.to_string_lossy().into_owned())
    }

    fn target(parent: &Path, name: &str) -> Result<PathBuf, String> {
        let path = Path::new(name);
        if path.file_name().is_none_or(|file| file != name) {
            return Err("Enter a single name for the KiCad project".into());
        }
        if !crate::files_root::allowed(parent) {
            return Err(format!(
                "The KiCad export folder {} is outside the file workspace",
                parent.display()
            ));
        }
        fs::create_dir_all(parent)
            .map_err(|error| format!("Open export folder {}: {error}", parent.display()))?;
        let parent = fs::canonicalize(parent)
            .map_err(|error| format!("Resolve export folder {}: {error}", parent.display()))?;
        let target = parent.join(path);
        if !crate::files_root::allowed(&target) {
            return Err(format!(
                "The KiCad export path {} is outside the file workspace",
                target.display()
            ));
        }
        match fs::symlink_metadata(&target) {
            Ok(_) => {
                return Err(format!(
                    "KiCad export destination {} already exists",
                    target.display()
                ));
            }
            Err(error) if error.kind() == io::ErrorKind::NotFound => {}
            Err(error) => {
                return Err(format!(
                    "Check KiCad export destination {}: {error}",
                    target.display()
                ));
            }
        }
        Ok(target)
    }

    struct Stage {
        path: PathBuf,
        published: bool,
    }

    impl Stage {
        fn new(parent: &Path) -> Result<Self, String> {
            let path = parent.join(format!(".brep-kicad-{}", brep_ecad_core::Uuid::new_v4()));
            let mut builder = fs::DirBuilder::new();
            #[cfg(unix)]
            {
                use std::os::unix::fs::DirBuilderExt;
                builder.mode(0o700);
            }
            builder
                .create(&path)
                .map_err(|error| format!("Stage KiCad export in {}: {error}", parent.display()))?;
            Ok(Self {
                path,
                published: false,
            })
        }
    }

    impl Drop for Stage {
        fn drop(&mut self) {
            if !self.published {
                let _ = fs::remove_dir_all(&self.path);
            }
        }
    }

    fn write(path: &Path, bytes: &[u8]) -> io::Result<()> {
        fs::create_dir_all(path.parent().unwrap())?;
        let mut file = fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?;
        file.write_all(bytes)?;
        file.sync_all()
    }

    fn publish(from: &Path, to: &Path) -> Result<(), String> {
        rename_exclusive(from, to).map_err(|error| publish_error(to, error))
    }

    fn publish_error(to: &Path, error: io::Error) -> String {
        if error.kind() == io::ErrorKind::AlreadyExists || fs::symlink_metadata(to).is_ok() {
            format!("KiCad export destination {} already exists", to.display())
        } else {
            format!("Publish KiCad export {}: {error}", to.display())
        }
    }

    #[cfg(any(target_os = "linux", target_os = "macos", windows))]
    use crate::store::rename_exclusive;

    #[cfg(not(any(target_os = "linux", target_os = "macos", windows)))]
    fn rename_exclusive(_from: &Path, _to: &Path) -> io::Result<()> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "exclusive project-directory rename is unavailable",
        ))
    }

}
