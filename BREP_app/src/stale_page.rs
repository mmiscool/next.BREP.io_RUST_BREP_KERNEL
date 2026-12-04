//! A page left running after the app was updated on its server.
//!
//! The page holds its own compiled wasm for as long as it is open, but every
//! worker it starts later (one history worker per document, one code worker
//! per script run) fetches its script and the wasm's JS glue again. Once the
//! server has been redeployed those are the NEW build's, and they cannot
//! instantiate the page's OLD module (`LinkError ... function import requires
//! a callable`). The documents already open keep working on the workers they
//! have; a document opened after the deploy never builds.
//!
//! The case this answers: a part opened from the PLM on a page
//! running 0.36.1, seven minutes after the server was redeployed with 0.37.0
//! (and 21 s after that server was restarted), showed an empty scene and "run
//! cancelled — the next edit rebuilds", which was wrong twice over (nobody
//! cancelled, and no edit could rebuild it). The only thing that fixes the
//! page is a reload, so this module says so and offers one that reopens the
//! document the user was looking at. A worker that stopped for another reason
//! (its script could not be fetched while the server restarted) gets the
//! plain "background worker stopped: reload the page" note and no card.
//!
//! Detection is the PAGE's, from what the engine kept of the worker's last
//! words (`brep_render::EngineState::runner_stopped`): under the mismatch
//! the `worker.js` that runs is the other deploy's, so nothing this build
//! adds to that script can be counted on. The `LinkError` in the text is the
//! browser's own; the sentence is what `worker.js` has said since 0.36.
//!
//! Everything but the reload itself is plain Rust and compiles natively, so
//! the wording and the reload address are under test.

use std::cell::Cell;

use eframe::egui;

use crate::document::Documents;

thread_local! {
    /// A worker of this page could not instantiate the page's wasm against
    /// the glue the server now serves. True until the page is reloaded.
    static UPDATED: Cell<bool> = const { Cell::new(false) };
}

/// Whether what a worker said when it failed to start means the app was
/// updated under the page (and not a network failure or a trap).
pub fn says_updated(said: &str) -> bool {
    said.contains("LinkError") || said.contains("the app was updated on the server")
}

/// Whether a worker of this page has failed that way.
pub fn updated() -> bool {
    UPDATED.with(Cell::get)
}

fn note_updated() {
    UPDATED.with(|flag| flag.set(true));
}

/// The history tree's note over a model that is not what its history says:
/// the worker that builds it is down (`stopped`, what it said), or its last
/// run was cancelled (`cancelled`, the feature it had reached; empty when it
/// had reached none). A stopped worker wins: the engine sets both, and
/// "cancelled, the next edit rebuilds" is false while the worker cannot start.
pub fn not_built_note(stopped: Option<&str>, cancelled: Option<&str>) -> Option<String> {
    if let Some(said) = stopped {
        return Some(if says_updated(said) {
            "not built — the app was updated on the server: reload the page".to_string()
        } else {
            "not built — the background worker stopped: reload the page".to_string()
        });
    }
    cancelled.map(|id| {
        if id.is_empty() {
            "run cancelled — the next edit rebuilds".to_string()
        } else {
            format!("run cancelled at {id} — edit or delete it to rebuild")
        }
    })
}

/// The page's query string for a reload that reopens revision `key`
/// (`part/<part>/rev/<revision>`, see `panels::plm_launch`): `search` with its
/// `open=` replaced by the key, or dropped when there is none to reopen. Every
/// other parameter is kept. Empty when nothing is left.
pub fn reload_search(search: &str, key: Option<&str>) -> String {
    let query = search.strip_prefix('?').unwrap_or(search);
    let mut pairs: Vec<String> = query
        .split('&')
        .filter(|pair| !pair.is_empty() && !pair.starts_with("open=") && *pair != "open")
        .map(str::to_string)
        .collect();
    if let Some(key) = key {
        pairs.push(format!("open={}", encode(key)));
    }
    if pairs.is_empty() {
        String::new()
    } else {
        format!("?{}", pairs.join("&"))
    }
}

/// Percent-encode a revision key for a query value. `/` stays: the launch
/// reads it either way, and the address stays readable.
fn encode(key: &str) -> String {
    let mut out = String::with_capacity(key.len());
    for byte in key.bytes() {
        match byte {
            b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' | b'/' => out.push(byte as char),
            other => out.push_str(&format!("%{other:02X}")),
        }
    }
    out
}

/// What the card says under its title, for `unsaved` documents with changes
/// the reload would lose.
pub fn card_text(unsaved: usize) -> String {
    let lost = match unsaved {
        0 => String::new(),
        1 => " One open document has unsaved changes: save it first, a reload discards them.".to_string(),
        n => format!(" {n} open documents have unsaved changes: save them first, a reload discards them."),
    };
    format!(
        "This page still runs the version from before the update, and that version can no longer start the \
         background workers that build models and run scripts. Documents opened since the update are not built. \
         Reload the page to continue.{lost}"
    )
}

/// The "app was updated, reload" card. Shown from the first document whose
/// worker failed that way until the page is reloaded; **Later** puts it away
/// for the documents seen so far (the history tree keeps its own note).
#[derive(Default)]
pub struct Card {
    /// How many stopped documents the user has already answered **Later** to.
    dismissed_at: Option<usize>,
}

impl Card {
    /// Read every open document's engine, then draw the card if the page is
    /// stale. `plm` is whether the session's store is the PLM, whose revision
    /// keys a reload can reopen.
    pub fn show(&mut self, ctx: &egui::Context, docs: &Documents, plm: bool) {
        let stopped = docs.iter().filter(|doc| doc.engine.runner_stopped().is_some_and(says_updated)).count();
        if stopped > 0 {
            note_updated();
        }
        if !updated() || self.dismissed_at.is_some_and(|seen| seen >= stopped) {
            return;
        }
        let unsaved = docs.iter().filter(|doc| doc.is_dirty()).count();
        let key = docs.active().name().filter(|_| plm).and_then(crate::plm::family::revision_key);
        let (mut reload, mut later) = (false, false);
        egui::Area::new(egui::Id::new("brep-stale-page-notice"))
            .anchor(egui::Align2::RIGHT_BOTTOM, egui::vec2(-12.0, -36.0))
            .order(egui::Order::Foreground)
            .show(ctx, |ui| {
                let theme = crate::theme::Theme::of(ui);
                crate::ui_kit::chrome_parts::overlay_card(&theme).show(ui, |ui| {
                    ui.set_max_width(360.0);
                    ui.label(crate::ui_kit::chrome_parts::title("BREP was updated on the server", &theme));
                    ui.add(egui::Label::new(card_text(unsaved)).wrap());
                    ui.horizontal(|ui| {
                        let hover = match &key {
                            Some(key) => format!("Loads the new version and opens {key} again."),
                            None => "Loads the new version.".to_string(),
                        };
                        reload = ui.add(crate::ui_kit::Button::primary("Reload page")).on_hover_text(hover).clicked();
                        later = ui.add(crate::ui_kit::Button::new("Later")).clicked();
                    });
                });
            });
        if later {
            self.dismissed_at = Some(stopped);
        }
        if reload {
            reload_page(key.as_deref());
        }
    }

    /// For the automation state: whether the card is on screen.
    pub fn shown(&self, docs: &Documents) -> bool {
        let stopped = docs.iter().filter(|doc| doc.engine.runner_stopped().is_some_and(says_updated)).count();
        (updated() || stopped > 0) && !self.dismissed_at.is_some_and(|seen| seen >= stopped)
    }
}

/// Reload the page onto the server's current build, reopening revision `key`
/// when there is one. Nothing off the web.
fn reload_page(key: Option<&str>) {
    #[cfg(target_arch = "wasm32")]
    if let Some(window) = web_sys::window() {
        let location = window.location();
        let now = location.search().unwrap_or_default();
        let next = reload_search(&now, key);
        // Assigning a different query navigates, which loads the page again;
        // the same query needs the reload said outright.
        if next == now || location.set_search(&next).is_err() {
            let _ = location.reload();
        }
    }
    #[cfg(not(target_arch = "wasm32"))]
    let _ = key;
}

