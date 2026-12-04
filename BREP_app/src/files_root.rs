//! `--files-root DIR`: the one folder a session may reach on this machine's
//! disk (a CAD session the PLM server runs for a user, whose files must not
//! include the server's).
//!
//! Set once at launch, before the store exists. Unset (every ordinary
//! launch), [`allowed`] is always true and nothing changes. Set, the file
//! store's every door that takes a path from the user checks it: the file
//! browser cannot enter, navigate or climb above the root, a read or a write
//! of an explicit path outside it fails, and its places list only what lies
//! inside. A path is judged after symlinks are resolved (of its nearest
//! existing ancestor, for a file not written yet), so a link inside the root
//! that points out of it does not open a way out.

use std::path::{Path, PathBuf};
use std::sync::OnceLock;

static ROOT: OnceLock<PathBuf> = OnceLock::new();

/// Confine this process to `dir` (created if missing). Only the first call
/// counts.
pub fn set(dir: &Path) -> Result<(), String> {
    std::fs::create_dir_all(dir).map_err(|e| format!("--files-root {}: {e}", dir.display()))?;
    let canonical = std::fs::canonicalize(dir).map_err(|e| format!("--files-root {}: {e}", dir.display()))?;
    let _ = ROOT.set(canonical);
    Ok(())
}

/// The root, when this process is confined.
pub fn root() -> Option<&'static Path> {
    ROOT.get().map(PathBuf::as_path)
}

/// Whether `path` lies inside the root (always, when there is none).
pub fn allowed(path: &Path) -> bool {
    match root() {
        None => true,
        Some(root) => inside(root, path),
    }
}

/// `path` canonicalized, or for a path that does not exist yet its nearest
/// existing ancestor canonicalized with the rest appended; `..` in the
/// missing tail is refused by [`inside`].
fn resolved(path: &Path) -> Option<PathBuf> {
    let absolute = if path.is_absolute() { path.to_path_buf() } else { std::env::current_dir().ok()?.join(path) };
    let mut tail = Vec::new();
    let mut probe = absolute.as_path();
    loop {
        if let Ok(found) = std::fs::canonicalize(probe) {
            let mut out = found;
            for part in tail.iter().rev() {
                out.push(part);
            }
            return Some(out);
        }
        tail.push(probe.file_name()?.to_os_string());
        probe = probe.parent()?;
    }
}

fn inside(root: &Path, path: &Path) -> bool {
    let Some(resolved) = resolved(path) else { return false };
    if resolved.components().any(|c| matches!(c, std::path::Component::ParentDir)) {
        return false;
    }
    resolved.starts_with(root)
}

