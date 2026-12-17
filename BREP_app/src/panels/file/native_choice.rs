//! The local-file choosers on the operating system's own dialog, on Windows
//! outside a PLM session ([`crate::native_dialog`]; owner 2026-12-05).
//!
//! The mode is armed exactly as for the in-app explorer (`dispatch`,
//! `request_pick_file`, `deliver`: the purpose's folder chosen, the name
//! proposed), and on its first frame [`FileDialog::show_native`] puts the OS
//! dialog up there instead of drawing the modal. Its answer goes through
//! [`FileDialog::take_native_choice`] into the same handlers the explorer's
//! confirm reaches, so a file chosen either way opens, saves, imports and is
//! remembered the same. That function is the platform-free half and is tested
//! on every host.
use super::*;

impl FileDialog {
    /// Whether the chooser now up is the OS dialog: Open, Save As, Import, the
    /// Save-file chooser, a panel's file chooser or the KiCad import's file
    /// step, where
    /// [`crate::native_dialog::enabled`] (Windows), outside a PLM session.
    pub(super) fn native_chooser(&self, store: &dyn ModelStore) -> bool {
        (native_mode(self.mode) || (self.mode == Mode::Kicad && self.kicad.wants_file()))
            && store.plm_client().is_none()
            && crate::native_dialog::enabled()
    }

    /// Put the OS dialog up for the armed mode (it blocks until answered) and
    /// act on the answer.
    pub(super) fn show_native(&mut self, docs: &mut Documents, store: &dyn ModelStore) {
        use crate::native_dialog::{pick_file, save_file};
        let folder = |purpose: Purpose| Some(browse_store(purpose, store).browser_location());
        let choice = match self.mode {
            Mode::Open => pick_file("Open model", folder(Purpose::Models).as_deref(), &[("BREP models", MODEL_EXTENSIONS)]),
            Mode::SaveAs => {
                let class = self.save_class;
                let file_name = class.file_name(self.name_buf.trim());
                let bare = |class: DocumentClass| [class.extension().trim_start_matches('.')];
                let labels: Vec<(DocumentClass, String, [&str; 1])> = DocumentClass::ALL
                    .iter()
                    .map(|c| (*c, format!("{} ({})", c.label(), c.extension()), bare(*c)))
                    .collect();
                // The document's own class first: Windows starts on the first filter.
                let mut filters: Vec<(&str, &[&str])> = Vec::new();
                for own in [true, false] {
                    for (_, label, extensions) in labels.iter().filter(|(c, _, _)| (*c == class) == own) {
                        filters.push((label.as_str(), extensions.as_slice()));
                    }
                }
                save_file("Save model as", folder(Purpose::Models).as_deref(), &file_name, &filters)
            }
            Mode::Import => pick_file("Import CAD file", folder(Purpose::Imports).as_deref(), &[("CAD / mesh", IMPORT_EXTENSIONS)]),
            Mode::Kicad => {
                let extension = self.kicad.kind().extension();
                let title = match self.kicad.kind() {
                    KicadKind::Symbol => "Import a symbol from KiCad",
                    KicadKind::Footprint => "Import a footprint from KiCad",
                };
                pick_file(title, folder(Purpose::Kicad).as_deref(), &[("KiCad", &[extension])])
            }
            Mode::PickFile => {
                let title = self.pick_request.as_ref().map(|(_, title)| title.clone()).unwrap_or_else(|| "Choose a file".into());
                let local = store.local_files().map(|local| local.browser_location());
                pick_file(&title, local.as_deref(), &[])
            }
            Mode::SaveFile => {
                let title = self.save_file.as_ref().map(|pending| pending.request.title.clone()).unwrap_or_else(|| "Save file".into());
                let name = self.save_name.trim().to_string();
                let extension = std::path::Path::new(&name).extension().map(|e| e.to_string_lossy().into_owned());
                let extensions: Vec<&str> = extension.iter().map(String::as_str).collect();
                let label = extension.as_deref().map(|e| format!("{} file", e.to_uppercase())).unwrap_or_default();
                let filters: Vec<(&str, &[&str])> = if extensions.is_empty() { Vec::new() } else { vec![(label.as_str(), &extensions[..])] };
                save_file(&title, folder(Purpose::Exports).as_deref(), &name, &filters)
            }
            _ => return,
        };
        self.take_native_choice(docs, store, choice);
    }

    /// The OS dialog answered: `Some` full path, or `None` for Cancel. The
    /// mode's own handler acts on it as on the explorer's confirm, the chosen
    /// file's folder is remembered for the purpose, and what the modal's
    /// status line would have said about a failure is a notice instead (no
    /// modal is left up to show it).
    pub(super) fn take_native_choice(&mut self, docs: &mut Documents, store: &dyn ModelStore, choice: Option<String>) {
        let mode = self.mode;
        self.open = false;
        self.status.clear();
        // Set by a branch that ends in a failure, which is said as a notice.
        let mut failed = false;
        let Some(path) = choice else {
            match mode {
                Mode::PickFile => self.pick_request = None,
                Mode::SaveFile => {
                    if self.save_file.take().is_some() {
                        self.status = "export cancelled: nothing written".into();
                    }
                }
                _ => {}
            }
            return;
        };
        let file_name = std::path::Path::new(&path).file_name().map(|n| n.to_string_lossy().into_owned()).unwrap_or_else(|| path.clone());
        let parent = std::path::Path::new(&path).parent().map(|p| p.to_string_lossy().into_owned()).filter(|p| !p.is_empty());
        // The explorer of `purpose` moves to the chosen file's folder, so the
        // next chooser (either kind) starts there and a write lands there.
        let arrive = |this: &mut Self, purpose: Purpose| -> Result<(), String> {
            let browse = browse_store(purpose, store);
            let Some(parent) = parent.as_deref() else {
                return Err(format!("'{path}' has no folder"));
            };
            browse.browser_navigate(parent)?;
            this.folders.insert(purpose, browse.browser_location());
            Ok(())
        };
        match mode {
            Mode::Open => {
                let _ = arrive(self, Purpose::Models);
                self.open_from_file(docs, store, &path);
            }
            Mode::SaveAs => {
                if let Err(e) = arrive(self, Purpose::Models) {
                    self.status = format!("save failed: {e}");
                    failed = true;
                } else {
                    if let Some(class) = DocumentClass::of_name(&file_name) {
                        self.save_class = class;
                    }
                    self.name_buf = document_class::strip_class_extension(&file_name).to_string();
                    let name = self.save_class.file_name(self.name_buf.trim());
                    // `false` with another question up (owned parts, PLM
                    // items) is that question; `false` alone is a refusal.
                    failed = !self.save_to_browser(docs, store, name) && !self.open;
                }
            }
            Mode::Import => {
                let _ = arrive(self, Purpose::Imports);
                match browse_store(Purpose::Imports, store).read_external_file(&path) {
                    Some(bytes) => match import_kind_with_contents(&path, &bytes) {
                        Some(kind) => {
                            if !self.import_file(kind, docs, store, path, bytes) {
                                return; // KiCad: its own dialog is up now.
                            }
                            self.close_after_import();
                        }
                        None => {
                            self.status = format!("unsupported import file: {file_name}");
                            failed = true;
                        }
                    },
                    None => {
                        self.status = format!("import failed: '{path}' could not be read");
                        failed = true;
                    }
                }
            }
            Mode::Kicad => {
                let _ = arrive(self, Purpose::Kicad);
                match browse_store(Purpose::Kicad, store).read_external_file(&path) {
                    Some(bytes) => {
                        // The import's next stages are its own dialog.
                        self.take_kicad_file(&path, &bytes, store);
                        if !self.kicad.wants_file() {
                            return;
                        }
                        // Still asking for a file: this one was refused. No
                        // OS dialog again at once; the notice says why.
                        self.open = false;
                        self.status = if self.kicad.status.is_empty() { format!("import failed: {file_name}") } else { self.kicad.status.clone() };
                        failed = true;
                    }
                    None => {
                        self.status = format!("import failed: '{path}' could not be read");
                        failed = true;
                    }
                }
            }
            Mode::PickFile => {
                if let Some(local) = store.local_files() {
                    if let Some(parent) = parent.as_deref() {
                        self.pick_folder = Some(parent.to_string());
                    }
                    match local.read_external_file(&path) {
                        Some(bytes) => {
                            if let Some((tag, _)) = self.pick_request.take() {
                                self.status = format!("chose {file_name}");
                                self.picked = Some((tag, PickedFile { name: file_name, path: Some(path), bytes }));
                            }
                            return;
                        }
                        None => {
                            self.pick_request = None;
                            self.status = format!("'{path}' could not be read");
                            failed = true;
                        }
                    }
                }
            }
            Mode::SaveFile => match arrive(self, Purpose::Exports) {
                Ok(()) => {
                    self.save_name = file_name;
                    // Written, or refused with the export still held: the
                    // status says which; the held export is dropped either
                    // way, as no chooser is left to retry it in.
                    let written = self.save_file(docs, store);
                    if !written && self.save_file.take().is_some() {
                        self.status = format!("{}: nothing written", self.status);
                        failed = true;
                    }
                }
                Err(e) => {
                    self.save_file = None;
                    self.status = format!("export failed: {e}: nothing written");
                    failed = true;
                }
            },
            _ => return,
        }
        if failed {
            docs.engine_mut().push_notice(self.status.clone());
        }
    }
}

/// The modes whose chooser is a local file: what the OS dialog stands in for.
pub(super) fn native_mode(mode: Mode) -> bool {
    matches!(mode, Mode::Open | Mode::SaveAs | Mode::Import | Mode::PickFile | Mode::SaveFile)
}
