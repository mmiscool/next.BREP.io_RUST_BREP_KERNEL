use brep_ecad_core::kicad::project::ChildSchematic;
use std::io::Read;
use std::path::{Component, Path, PathBuf};

fn relative_child_path(declared: &str) -> Result<PathBuf, String> {
    let portable = declared.replace('\\', "/");
    let path = Path::new(&portable);
    let drive = portable.as_bytes().get(1) == Some(&b':');
    if portable.starts_with('/') || path.is_absolute() || drive {
        return Err(format!(
            "Child schematic '{declared}' uses an absolute path"
        ));
    }
    if path.components().any(|part| part == Component::ParentDir) {
        return Err(format!(
            "Child schematic '{declared}' uses a '..' path component"
        ));
    }
    if path
        .extension()
        .and_then(|extension| extension.to_str())
        .is_none_or(|extension| !extension.eq_ignore_ascii_case("kicad_sch"))
    {
        return Err(format!(
            "Child schematic '{declared}' needs a relative .kicad_sch file"
        ));
    }
    Ok(path.to_path_buf())
}

fn canonical_project_child(project: &Path, declared: &str) -> Result<PathBuf, String> {
    let relative = relative_child_path(declared)?;
    let parent = project
        .parent()
        .filter(|path| !path.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let directory = std::fs::canonicalize(parent).map_err(|error| {
        format!("Cannot resolve directory for child schematic '{declared}': {error}")
    })?;
    let candidate = directory.join(relative);
    let canonical = std::fs::canonicalize(&candidate)
        .map_err(|error| format!("Cannot open child schematic '{declared}': {error}"))?;
    if !canonical.starts_with(&directory) {
        return Err(format!(
            "Child schematic '{declared}' resolves outside the project directory"
        ));
    }
    Ok(canonical)
}

pub(super) fn read(project: &Path, declared: &str) -> Result<ChildSchematic, String> {
    let child = canonical_project_child(project, declared)?;
    if !crate::files_root::allowed(project) || !crate::files_root::allowed(&child) {
        return Err(format!(
            "Child schematic '{declared}' is outside the allowed files location"
        ));
    }
    let open_error = |error| format!("Cannot open child schematic '{declared}': {error}");
    if !child.metadata().map_err(open_error)?.is_file() {
        return Err(format!(
            "Child schematic '{declared}' is not a regular file"
        ));
    }
    const SCHEMATIC_LIMIT: usize = 32 * 1024 * 1024;
    let mut content = Vec::new();
    std::fs::File::open(&child)
        .map_err(open_error)?
        .take(SCHEMATIC_LIMIT as u64 + 1)
        .read_to_end(&mut content)
        .map_err(open_error)?;
    if content.len() > SCHEMATIC_LIMIT {
        return Err(format!(
            "Child schematic '{declared}' exceeds the 32 MiB import limit"
        ));
    }
    let text = String::from_utf8(content)
        .map_err(|_| format!("Child schematic '{declared}' is not UTF-8 text"))?;
    Ok(ChildSchematic { path: child, text })
}

