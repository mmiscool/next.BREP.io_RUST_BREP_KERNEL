//! The operating system's own file dialogs, on Windows only; connected to the
//! PLM, the app's common dialogs stay.
//!
//! The File dialog ([`crate::panels::file::FileDialog`]) asks `enabled`
//! before it draws a local-file chooser (Open, Save As, Import, the Save-file
//! chooser and the file chooser a panel asks for) and, outside a PLM session,
//! shows the Windows dialog instead of the in-app explorer. Everywhere else,
//! and in a PLM session, the common in-app explorer stays.
//!
//! The Windows dialog is modal and blocks the window's thread until the user
//! answers, so it is also off wherever no one at this machine would answer
//! it: while the MCP automation server is serving (a script drives the
//! in-app explorer by its hit keys), in the headless automation host
//! (`brep-mcp`, which builds the app with `automation` and without `mcp`),
//! in the remote GUI stream (`suppress`), and when `BREP_INAPP_FILE_DIALOGS`
//! is set in the environment. A process confined by `--files-root` keeps the
//! in-app explorer too: the OS dialog would browse the whole machine.
//!
//! Off Windows every function here is a stub: `enabled` is `false` and the
//! pickers answer `None`, so the call sites compile and are tested on every
//! platform.

/// A dialog filter: its label and its extensions without the dot
/// (`("STEP", &["step", "stp"])`).
pub type Filter<'a> = (&'a str, &'a [&'a str]);

/// Whether the local-file choosers use the OS dialog in this process: on
/// Windows, unless `BREP_INAPP_FILE_DIALOGS` is set, automation is serving,
/// the GUI is streamed or the process is confined to a files root.
/// The caller also keeps the in-app explorer in a PLM session.
pub fn enabled() -> bool {
    #[cfg(windows)]
    {
        !SUPPRESSED.load(std::sync::atomic::Ordering::Relaxed)
            && !cfg!(all(feature = "automation", not(feature = "mcp")))
            && std::env::var_os("BREP_INAPP_FILE_DIALOGS").is_none()
            && crate::files_root::root().is_none()
            && !automation_serving()
    }
    #[cfg(not(windows))]
    {
        false
    }
}

static SUPPRESSED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Keep the in-app choosers for the rest of the process: the window is not
/// on this machine's screen (`brep-app --stream`).
pub fn suppress() {
    SUPPRESSED.store(true, std::sync::atomic::Ordering::Relaxed);
}

/// The embedded MCP server is starting or serving.
#[cfg(windows)]
fn automation_serving() -> bool {
    #[cfg(feature = "mcp")]
    {
        !matches!(crate::mcp::status(), crate::mcp::Status::Stopped { .. })
    }
    #[cfg(not(feature = "mcp"))]
    {
        false
    }
}

/// Ask for an existing file. `folder` is where the dialog starts (ignored
/// when it is not a folder). `None` when the user cancelled.
pub fn pick_file(title: &str, folder: Option<&str>, filters: &[Filter<'_>]) -> Option<String> {
    #[cfg(windows)]
    {
        let dialog = dialog(title, folder, filters);
        dialog.pick_file().map(|path| path.to_string_lossy().into_owned())
    }
    #[cfg(not(windows))]
    {
        let _ = (title, folder, filters);
        None
    }
}

/// Ask where to save a file: the full path the user chose (the dialog itself
/// confirms an overwrite), or `None` when the user cancelled. `file_name`
/// fills the name field.
pub fn save_file(title: &str, folder: Option<&str>, file_name: &str, filters: &[Filter<'_>]) -> Option<String> {
    #[cfg(windows)]
    {
        let dialog = dialog(title, folder, filters).set_file_name(file_name);
        dialog.save_file().map(|path| path.to_string_lossy().into_owned())
    }
    #[cfg(not(windows))]
    {
        let _ = (title, folder, file_name, filters);
        None
    }
}

#[cfg(windows)]
fn dialog(title: &str, folder: Option<&str>, filters: &[Filter<'_>]) -> rfd::FileDialog {
    let mut dialog = rfd::FileDialog::new().set_title(title);
    if let Some(folder) = folder.map(std::path::Path::new).filter(|folder| folder.is_dir()) {
        dialog = dialog.set_directory(folder);
    }
    for (label, extensions) in filters {
        if !extensions.is_empty() {
            dialog = dialog.add_filter(*label, extensions);
        }
    }
    // Every filter list ends with all files, as Windows dialogs do.
    if !filters.is_empty() {
        dialog = dialog.add_filter("All files", &["*"]);
    }
    dialog
}
