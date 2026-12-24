//! The dockable / tabbed side-panel layout — an `egui_tiles` tree that hosts
//! every side-panel section AND the 3D viewport as tiles the user can split,
//! tab, resize, and drag-rearrange (IDE-style), with the layout persisted.
//!
//! This is **workbench-agnostic**, and strictly so: EVERY pane lives in the
//! tree permanently, at whatever position the user dragged it to, and selecting
//! a workbench changes nothing but VISIBILITY. A pane the active workbench does
//! not claim ([`workbench::panel_visible`]) is hidden *in place* — never removed
//! and re-inserted — so a workbench switch can no longer re-arrange the layout.
//! Positions / tabs / splits come from one shared, persisted layout. New
//! workbench panes plug in with one [`PaneKind`] arm.
//!
//! Structure:
//! * [`PaneKind`] — the serde discriminant of a tile; carries NO state.
//! * [`DockState`] — owns the `Tree<PaneKind>`, load/save/reconcile, and the
//!   per-frame workbench visibility pass
//!   (`DockState::apply_workbench_visibility`). One field on `BrepApp`.
//! * `DockBehavior` — a transient, per-frame `egui_tiles::Behavior` built from
//!   disjoint `&mut` borrows of the app's panels + engine (see [`DockContext`]);
//!   its `pane_ui` just delegates to each panel's existing `show(...)`.
//!
//! The shell draws the tree ONLY in normal modeling mode. In sketch / ref-select
//! mode it bypasses the tree and draws the viewport directly (see `app.rs`), so
//! the side panes simply don't appear — no reliance on container-visibility
//! edge cases.

use eframe::egui;
use egui_tiles::{
    Behavior, Container, EditAction, TabState, Tile, TileId, Tiles, Tree, UiResponse,
};
use serde::{Deserialize, Serialize};

use crate::document::Documents;
use crate::panels::assembly_constraints::AssemblyConstraintsPanel;
use crate::panels::component_actions::ComponentActionRequest;
use crate::panels::bom::BomPanel;
use crate::panels::document_tabs::TabsOutcome;
use crate::panels::expressions::ExpressionsPanel;
use crate::panels::history::HistoryPanel;
use crate::panels::scene::ScenePanel;
use crate::panels::update_components::UpdateComponents;
use crate::panels::wire_harness::WireHarnessPanel;
use crate::panels::cam::CamPanel;
use crate::panels::pmi::PmiPanel;
use crate::panels::qualify::QualifyPanel;
use crate::panels::family_table_editor::FamilyTableEditor;
use crate::panels::sheets::SheetsPanel;
use crate::store::{ModelStore, DOCK_LAYOUT_KEY};
use brep_render::engine_state::EngineState;
use crate::viewport::Viewport;
use crate::workbench;

/// One tile in the dock tree. A pure discriminant — every panel's real state
/// lives on its own struct (a field of `BrepApp`), reached in `pane_ui`.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Serialize, Deserialize)]
pub enum PaneKind {
    /// ONE OPEN MODEL's 3D view, keyed by [`crate::document::Document::id`].
    ///
    /// These are the document tabs: they all live in a single `Tabs` container
    /// — the DOCUMENT GROUP — whose tab bar IS the model switcher, so the pane
    /// showing 3D views is tabbed by egui_tiles itself rather than carrying a
    /// second hand-drawn strip inside it.
    ///
    /// The id is process-unique and therefore meaningless in a RELOADED layout;
    /// `DockState::sync_document_panes` renumbers whatever it finds onto the
    /// live documents, which is what makes the persisted layout survive.
    Document(u64),
    /// Index into the persisted, owned plugin ID table (never reused).
    Plugin(u64),
    History,
    AssemblyConstraints,
    Bom,
    /// The wire-harness connection list (claimed by the Wire harness
    /// workbench).
    WireHarness,
    /// The PMI view tree (claimed by Modeling, Sheet Metal and Assembly).
    Pmi,
    /// The drawing SHEETS the PMI views are placed on (claimed by the PMI
    /// workbench beside the view tree).
    Sheets,
    Scene,
    Expressions,
    /// The parts library of the active eCAD editor (claimed by Diagram and
    /// PCB): `Editor::library_panel`.
    EcadLibrary,
    /// The active eCAD editor's inspector (claimed by all four eCAD
    /// workbenches): `Editor::inspector` for Diagram and PCB, the symbol or
    /// pads editor's `properties` for Symbol and Pads.
    EcadInspector,
    /// The part's declared connection points: its port groups, their purpose,
    /// and the pin/point and ports-tail consistency reports. Claimed by NO
    /// workbench and gated on the DOCUMENT instead — it is on screen exactly
    /// while the part declares connection points
    /// ([`workbench::QUALIFY_PANEL_ID`]).
    Qualify,
    /// A family seed's member table. Claimed by no workbench and gated on the
    /// DOCUMENT, like Qualify: on screen exactly while a `.fbrep` is edited
    /// ([`workbench::FAMILY_TABLE_PANEL_ID`]).
    FamilyTable,
    /// Every PLM panel, as sections of one pane ([`crate::panels::plm_host`]).
    /// Claimed by no workbench and gated on the SESSION: on screen exactly
    /// while the store is a PLM ([`workbench::PLM_PANEL_ID`]).
    Plm,
    /// The CAM browser tree: setups and their operations, NC programs and the
    /// tool library (claimed by the CAM workbench).
    Cam,
    /// Manufacturing instructions: the step tree and the selected step's
    /// editor (claimed by the Instructions workbench).
    Instructions,
    /// The in-app instructions player, shop or customer mode (claimed by the
    /// Instructions workbench).
    InstructionsPlayer,
    /// Motion studies: the studies and the active one's timeline (claimed by
    /// the Simulation workbench).
    Simulation,
}

impl PaneKind {
    /// The side panes in default TAB-STRIP order (excludes the viewport): the
    /// three unclaimed panes first, then the workbench-claimed ones. Every one
    /// of them is in the tree at all times — the workbench only hides them — so
    /// this is the order of the default left-hand tab strip, left to right.
    const SIDE: [PaneKind; 17] = [
        PaneKind::History,
        PaneKind::Scene,
        PaneKind::Expressions,
        PaneKind::AssemblyConstraints,
        PaneKind::Bom,
        PaneKind::WireHarness,
        PaneKind::Pmi,
        PaneKind::Sheets,
        PaneKind::EcadLibrary,
        PaneKind::EcadInspector,
        PaneKind::Qualify,
        PaneKind::FamilyTable,
        PaneKind::Plm,
        PaneKind::Cam,
        PaneKind::Instructions,
        PaneKind::InstructionsPlayer,
        PaneKind::Simulation,
    ];

    /// The side panes an automation caller can name — `Self::SIDE` under a
    /// public name, so `describe_panes` / `show_pane` enumerate the dock rather
    /// than keeping a second list of it.
    pub const ALL: [PaneKind; 17] = Self::SIDE;

    /// Human tab title.
    pub fn title(self) -> &'static str {
        match self {
            // Only a fallback: the real per-document title (file name + dirty
            // marker) comes from `DockBehavior::tab_title_for_pane`, which can
            // reach the open documents.
            PaneKind::Document(_) => "3D View",
            PaneKind::Plugin(_) => "Plugin",
            PaneKind::History => "History",
            // The component TREE. It was titled "BOM" before the BOM
            // existed; now that there is a real columned parts list next to
            // it, the honest name is what it draws.
            PaneKind::Bom => "BOM",
            PaneKind::AssemblyConstraints => "Constraints",
            PaneKind::WireHarness => "Wire Harness",
            PaneKind::Pmi => "PMI",
            PaneKind::Sheets => "Sheets",
            PaneKind::Scene => "Scene",
            PaneKind::Expressions => "Expressions",
            PaneKind::EcadLibrary => "Assembly parts",
            PaneKind::EcadInspector => "Inspector",
            PaneKind::Qualify => "Qualify",
            PaneKind::FamilyTable => "Family table",
            PaneKind::Plm => "PLM",
            PaneKind::Cam => "CAM",
            PaneKind::Instructions => "Instructions",
            PaneKind::InstructionsPlayer => "Player",
            PaneKind::Simulation => "Simulation",
        }
    }

    /// The workbench-registry panel id this pane is claimed under, or `None` for
    /// the viewport (which is not a workbench-filterable panel). Must match the
    /// ids used in `app.rs`'s old `panel_visible` gates + `workbench::assembly`.
    fn panel_id(self) -> Option<&'static str> {
        match self {
            PaneKind::Document(_) | PaneKind::Plugin(_) => None,
            PaneKind::History => Some("history"),
            PaneKind::Bom => Some(workbench::assembly::BOM_PANEL_ID),
            PaneKind::AssemblyConstraints => Some(workbench::assembly::CONSTRAINTS_PANEL_ID),
            PaneKind::WireHarness => Some(workbench::wire_harness::PANEL_ID),
            PaneKind::Pmi => Some(workbench::pmi::PANEL_ID),
            PaneKind::Sheets => Some(workbench::drawing::SHEETS_PANEL_ID),
            PaneKind::Scene => Some("scene"),
            PaneKind::Expressions => Some("expressions"),
            PaneKind::EcadLibrary => Some(workbench::ecad::LIBRARY_PANEL_ID),
            PaneKind::EcadInspector => Some(workbench::ecad::INSPECTOR_PANEL_ID),
            PaneKind::Qualify => Some(workbench::QUALIFY_PANEL_ID),
            PaneKind::FamilyTable => Some(workbench::FAMILY_TABLE_PANEL_ID),
            PaneKind::Plm => Some(workbench::PLM_PANEL_ID),
            PaneKind::Cam => Some(workbench::cam::PANEL_ID),
            PaneKind::Instructions => Some(workbench::instructions::PANEL_ID),
            PaneKind::InstructionsPlayer => Some(workbench::instructions::PLAYER_PANEL_ID),
            PaneKind::Simulation => Some(workbench::simulation::PANEL_ID),
        }
    }

    /// `Self::visible_in` under a public name, so `show_pane` can refuse a
    /// pane the active workbench does not carry instead of no-op'ing.
    pub fn visible_under_workbench(self, wb: &str, panels: &workbench::ButtonState) -> bool {
        self.visible_in(wb, panels)
    }

    /// Whether this pane is visible under workbench `wb`, for this document.
    /// The viewport is always visible; side panes defer to
    /// [`workbench::panel_visible`], which answers both halves — the workbench
    /// claim AND, for a conditional pane like Qualify, the document.
    fn visible_in(self, wb: &str, panels: &workbench::ButtonState) -> bool {
        match self.panel_id() {
            None => true,
            Some(id) => workbench::panel_visible(wb, id, panels),
        }
    }
}

/// **The dialog door.** Which dynamically generated dialog is open, per HOSTING
/// PANE, as of one frame — read by [`DialogTargets::read`], diffed by
/// [`DockState::surface_opened_dialogs`], which brings the host pane's tab
/// forward for every dialog that JUST opened.
///
/// # Why a watcher and not a setter
///
/// The obvious door is "one function that sets the form target and calls
/// `show_pane`". It cannot be written: the openers do not share a place that
/// can reach the dock.
///
/// * Three of the four targets are set INSIDE the engine, as a side effect of
///   the add: `EngineState::pmi_add_annotation`, `sheet_place_view`,
///   `sheet_add_dimension`, `sheet_add_ordinate`, `sheet_new_section` / `_detail`, and the kernel's own
///   `open: true` on a minted constraint. `brep_render` knows nothing of a
///   dock and must not.
/// * Two are set from VIEWPORT draw code — a PMI label double click
///   (`viewport::labels` → `pmi_label_double_clicked`) and a constraint label click
///   (`constraint_label_clicked`) — which runs inside the dock's own draw, with
///   the tree already borrowed.
/// * The rest are set inside a PANEL's `show(ui, state)`, which is handed an
///   engine and a `Ui` and deliberately nothing else.
/// * The automation commands (`pmi_add_annotation`, `assembly_add_constraint`,
///   `sheet_add_dimension`) open a form with no UI frame involved at all.
///
/// So the door watches the TARGET instead of the caller: one read per frame,
/// one comparison, and every present and future opener is covered without a
/// line of its own.
///
/// # Why every target carries a COUNT
///
/// The one thing a pure state diff cannot see is a form RE-opened on the same
/// subject: the id does not move, so the open reads as "nothing happened" and
/// the pane stays behind its tab — the one case where the user is CERTAIN to be
/// looking somewhere else, because re-opening a form you can already see is not
/// a gesture anyone makes. So every target is `(subject, open count)`, and each
/// of the four has a monotonic counter its openers go through:
/// `HistoryPanel::open_form` (the context bar's "Edit owning feature" on the
/// feature whose form is already up), `EngineState::pmi_dialog_opens` and
/// `sheet_object_opens` (a viewport label double click, a double click on the same
/// dimension on the paper) and `assembly_constraint_opens` (a constraint label click).
/// A close never counts, so the rule below still reads "opened", not "changed".
///
/// The one opener that reaches no counter is the kernel minting a constraint
/// `open: true`, which never passes `assembly_set_constraint_open`. It needs
/// none: a new constraint brings a new id, and the subject half sees that.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct DialogTargets {
    /// The document these targets were read from. A document SWITCH re-baselines
    /// rather than surfacing: doc A's tree and doc B's open annotation are not a
    /// dialog the user just opened.
    document: u64,
    /// The History pane's open feature form: its subject and
    /// `HistoryPanel::form_opens`.
    feature: (Option<String>, u64),
    /// The PMI pane's open annotation or view form, and `pmi_dialog_opens`.
    pmi: (Option<String>, u64),
    /// Whether that open form is a STEP of the active exploded view (an
    /// explode or hide row of a view that has explode steps). Such a step has
    /// two panes that edit it — PMI's tree and the Constraints pane's
    /// exploded-view section — see [`DockState::surface_opened_dialogs`].
    pmi_exploded_step: bool,
    /// The Constraints pane's open constraint form, and
    /// `assembly_constraint_opens`.
    constraint: (Option<String>, u64),
    /// The Sheets pane's open sheet / placed-view / dimension form, and
    /// `sheet_object_opens`.
    sheet: (Option<String>, u64),
}

impl DialogTargets {
    /// Read this frame's targets. `document` is the ACTIVE document's id and
    /// `engine` its engine — the two must agree, or a switch reads as an open.
    pub fn read(history: &HistoryPanel, engine: &EngineState, document: u64) -> Self {
        let (feature, opens) = history.form_open();
        Self {
            document,
            feature: (feature.map(str::to_string), opens),
            pmi: (
                engine
                    .pmi_open_annotation()
                    .or(engine.pmi_open_view())
                    .map(str::to_string),
                engine.pmi_dialog_opens(),
            ),
            pmi_exploded_step: engine.pmi_open_annotation().is_some_and(|open| {
                engine.pmi_active_view().is_some_and(|view| {
                    engine.is_exploded_view(view)
                        && engine.pmi_state().find_view(view).is_some_and(|view| {
                            view.annotations
                                .iter()
                                .any(|a| a.id() == open && matches!(a.kind.as_str(), "explode" | "hide"))
                        })
                })
            }),
            constraint: (engine.assembly_open_constraint(), engine.assembly_constraint_opens()),
            sheet: (
                engine.sheet_open_object().map(str::to_string),
                engine.sheet_object_opens(),
            ),
        }
    }
}

/// The dock layout: the tile tree + a dirty flag so a user layout edit persists.
/// One field on `BrepApp`.
#[derive(Default)]
struct CompactDock {
    active: bool,
    open: bool,
    pane: Option<PaneKind>,
    hits: std::collections::HashMap<String, egui::Rect>,
    sheet: Sheet,
    /// The bottom bar under the 3D view this frame (touch modeling layout,
    /// no sheet): where the offer strip draws (mobile editing A2).
    bar: Option<egui::Rect>,
    /// The tab rail's content height last frame. When it is taller than the
    /// view (a phone held landscape) and the bar is up, the rail runs down
    /// through the bar and the bar's contents start right of it.
    rail_need: f32,
}

/// The touch layout's bottom bar: the offer strip's tiles and their margins.
/// Always reserved while modeling (not only with a selection), so selecting
/// never resizes the 3D view and the camera never jumps.
pub(crate) const MOBILE_BAR_H: f32 = crate::panels::action_rail::STRIP_TILE.y + 16.0;

// --- The phone's bottom sheet (mobile editing A1, owner go 2026-12-06) -------
//
// On a phone (`viewport::touch::phone`) the open feature form is drawn in a
// sheet across the bottom of the view instead of in the side drawer: the SAME
// History pane, drawn by the same `pane_ui`, only placed elsewhere. The sheet
// is not an overlay: the 3D view is drawn in the part above it, so the
// camera's fit and orbit centre, the handles, labels and pick list all live in
// what the user can see. A grab bar drags it taller, or down to a one-line
// peek (the form's title and Done). The other panes stay on the rail.

/// The grab bar's height (the whole bar takes the drag; 44-pt floor met with
/// the peek row below it).
const SHEET_GRAB: f32 = 24.0;
/// The peek's row: the form's title and Done.
const SHEET_PEEK_ROW: f32 = 52.0;
/// Below this height a released drag lands on the peek.
const SHEET_MIN_OPEN: f32 = 140.0;
/// The tallest the sheet goes, as a share of the area under the toolbar: the
/// model keeps a strip above it.
const SHEET_MAX_SHARE: f32 = 0.85;
const SHEET_PEEK_REQUEST: &str = "brep-mobile-sheet-peek";

/// Ask the phone's sheet to drop to its one-line peek next frame (a handle
/// drag on the model shows the feature it edits without covering it).
/// No effect off a phone or with no form open.
pub(crate) fn request_sheet_peek(ctx: &egui::Context) {
    let pass = ctx.cumulative_pass_nr();
    ctx.data_mut(|d| d.insert_temp(egui::Id::new(SHEET_PEEK_REQUEST), pass));
}

/// Passes a peek request waits for its sheet (the form it asks about opens on
/// the frame it was made, or the next); past that it lapses, so a request for a
/// form that never opened cannot make a later form start peeked.
const SHEET_PEEK_WAIT: u64 = 2;

/// Whether a peek request applies now: taken when the sheet is up, dropped once
/// it has waited [`SHEET_PEEK_WAIT`] passes without one.
fn take_sheet_peek(ctx: &egui::Context, sheet_on: bool) -> bool {
    let id = egui::Id::new(SHEET_PEEK_REQUEST);
    let Some(at) = ctx.data(|d| d.get_temp::<u64>(id)) else { return false };
    if sheet_on || ctx.cumulative_pass_nr().saturating_sub(at) > SHEET_PEEK_WAIT {
        ctx.data_mut(|d| d.remove_temp::<u64>(id));
    }
    sheet_on
}

#[derive(Default)]
struct Sheet {
    /// The height the user dragged it to; `None` = a third of the area.
    height: Option<f32>,
    peek: bool,
    /// The form-open count the sheet last showed: a newly opened form starts
    /// at the user's open height, never at the peek.
    form_opens: u64,
    /// Where the sheet drew this frame (`None` = not shown).
    rect: Option<egui::Rect>,
}

impl Sheet {
    fn peek_height() -> f32 {
        SHEET_GRAB + SHEET_PEEK_ROW
    }

    /// The sheet's height in an area `area` points tall.
    fn height_in(&self, area: f32) -> f32 {
        let max = (area * SHEET_MAX_SHARE).max(Self::peek_height());
        if self.peek {
            return Self::peek_height().min(max);
        }
        self.height.unwrap_or(area / 3.0).clamp(SHEET_MIN_OPEN.min(max), max)
    }

    /// A drag released at `height`: under the open minimum it lands on the
    /// peek (keeping the last open height), else it stays where it was left.
    fn release_at(&mut self, height: f32, area: f32) {
        if height < SHEET_MIN_OPEN {
            self.peek = true;
        } else {
            self.peek = false;
            self.height = Some(height.min(area * SHEET_MAX_SHARE));
        }
    }
}

/// Shared mobile tab artwork, also used by the sketch entity panel.
pub(crate) fn mobile_tab(ui: &mut egui::Ui, title: &str, selected: bool) -> egui::Response {
    let font = crate::theme::Theme::of(ui).font(crate::theme::Text::Label);
    let galley = ui.painter().layout_no_wrap(title.to_string(), font, ui.visuals().text_color());
    let height = (galley.size().x + 20.0).max(44.0);
    let (rect, response) = ui.allocate_exact_size(egui::vec2(44.0, height), egui::Sense::click());
    if ui.is_rect_visible(rect) {
        // The rail's tab look: the active pane on `accent.muted` with a 2 px
        // accent bar beside it, the others in `text.secondary` on the hover
        // overlay (ui-refresh-spec section 5, tabs on rails).
        let theme = crate::theme::Theme::of(ui);
        let c = &theme.colors;
        let fill = if selected {
            c.accent_muted
        } else if response.hovered() {
            c.hover
        } else {
            egui::Color32::TRANSPARENT
        };
        ui.painter().rect_filled(rect, crate::theme::radius::INPUT, fill);
        if selected {
            let bar = egui::Rect::from_min_max(rect.left_top() + egui::vec2(0.0, 6.0), egui::pos2(rect.left() + crate::theme::RING, rect.bottom() - 6.0));
            ui.painter().rect_filled(bar, 1.0, c.accent_ring);
        }
        let ink = if selected { c.text_primary } else { c.text_secondary };
        let pos = rect.center() + egui::vec2(-galley.size().y / 2.0, galley.size().x / 2.0);
        ui.painter().add(egui::epaint::TextShape::new(pos, galley, ink).with_angle(-std::f32::consts::FRAC_PI_2).with_override_text_color(ink));
    }
    response
}

/// Bound the rail explicitly: a floating Area's remembered size must not cap
/// the scroll region, especially after a short landscape viewport is rotated.
/// The tab rail's column: its 44-pt tabs and their margins.
const RAIL_W: f32 = 52.0;

/// Draw the tab rail down `view`'s left edge; returns the tabs' full height
/// (what the rail needs to show every tab without scrolling).
fn mobile_tabs(
    ctx: &egui::Context,
    view: egui::Rect,
    available: &[PaneKind],
    pane: &mut PaneKind,
    open: &mut bool,
    hits: &mut std::collections::HashMap<String, egui::Rect>,
) -> f32 {
    egui::Area::new(egui::Id::new("brep-mobile-panel-tabs"))
        .order(egui::Order::Middle).fixed_pos(view.left_top() + egui::vec2(2.0, 4.0))
        .movable(false).show(ctx, |ui| {
            ui.set_width(44.0);
            // Area remembers its previous content size. A ScrollArea
            // otherwise inherits that short height and cannot grow
            // back to the viewport's height.
            // Reset it every frame, including after browser rotation.
            ui.set_height((view.height() - 8.0).max(44.0));
            egui::ScrollArea::vertical().id_salt("mobile-panel-tabs")
                .scroll_bar_visibility(egui::scroll_area::ScrollBarVisibility::AlwaysHidden)
                .max_height((view.height() - 8.0).max(44.0)).show(ui, |ui| {
                    for kind in available {
                        let selected = *open && *pane == *kind;
                        let tab = mobile_tab(ui, kind.title(), selected);
                        if ui.clip_rect().contains_rect(tab.rect) {
                            hits.insert(format!("tab:{}", kind.title()), tab.rect);
                            if selected { hits.insert("close".into(), tab.rect); }
                        }
                        if tab.clicked() {
                            *open = !selected;
                            *pane = *kind;
                            ui.ctx().request_repaint();
                        }
                    }
                })
                .content_size
                .y
        })
        .inner
}

/// Draw the phone's sheet in `rect`: the grab bar, then the open form (the
/// History pane, as the drawer would draw it) or, at the peek, its title and
/// Done. `area` is the height the sheet and the view share.
fn sheet_ui(
    ui: &mut egui::Ui,
    rect: egui::Rect,
    area: f32,
    sheet: &mut Sheet,
    hits: &mut std::collections::HashMap<String, egui::Rect>,
    behavior: &mut DockBehavior<'_>,
    history: TileId,
) {
    let theme = crate::theme::Theme::of(ui);
    let c = theme.colors;
    ui.painter().rect_filled(rect, 0.0, ui.visuals().panel_fill);
    ui.painter().hline(rect.x_range(), rect.top(), egui::Stroke::new(1.0, c.border_subtle));
    // --- the grab bar: drag to resize, tap to switch peek / open ------------
    let grab = egui::Rect::from_min_size(rect.min, egui::vec2(rect.width(), SHEET_GRAB));
    let response = ui.interact(grab, egui::Id::new("brep-mobile-sheet-grab"), egui::Sense::click_and_drag());
    let handle = egui::Rect::from_center_size(grab.center(), egui::vec2(44.0, 5.0));
    ui.painter().rect_filled(handle, 2.5, if response.dragged() { c.accent_ring } else { c.text_disabled });
    hits.insert("sheet:grab".into(), grab);
    if response.dragged() {
        if let Some(pointer) = response.interact_pointer_pos() {
            // Follow the finger live; the drop decides peek or open.
            sheet.peek = false;
            sheet.height = Some((rect.bottom() - pointer.y).clamp(Sheet::peek_height(), area * SHEET_MAX_SHARE));
            ui.ctx().request_repaint();
        }
    }
    if response.drag_stopped() {
        sheet.release_at(sheet.height.unwrap_or(area / 3.0), area);
    } else if response.clicked() {
        sheet.peek = !sheet.peek;
    }
    let body = egui::Rect::from_min_max(egui::pos2(rect.left(), grab.bottom()), rect.max);
    let mut body_ui = ui.new_child(egui::UiBuilder::new().max_rect(body.shrink2(egui::vec2(6.0, 0.0))).layout(egui::Layout::top_down(egui::Align::Min)));
    body_ui.set_clip_rect(body);
    if sheet.peek {
        // The peek: the form's title and Done, nothing else. The form is not
        // drawn, so its guard and gizmo arming run here.
        behavior.history.sync_undrawn_form(behavior.docs.engine_mut());
        let title = behavior.history.form_title(behavior.docs.engine()).unwrap_or_default();
        let mut done = false;
        body_ui.horizontal_centered(|ui| {
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let button = crate::ui_kit::chrome_parts::fill_button(ui, egui::vec2(84.0, 44.0), "Done", false);
                hits.insert("sheet:done".into(), button.rect);
                done = button.clicked();
                ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    let head = ui.add(egui::Label::new(egui::RichText::new(&title).heading()).truncate().sense(egui::Sense::click()));
                    hits.insert("sheet:title".into(), head.rect);
                    // The title opens the sheet again, as the grab bar does.
                    if head.clicked() { sheet.peek = false; }
                });
            });
        });
        if done {
            behavior.history.close_form(behavior.docs.engine_mut());
        }
    } else {
        let mut pane = PaneKind::History;
        let _ = behavior.pane_ui(&mut body_ui, history, &mut pane);
        // A tapped field the sheet's bottom edge cuts off lifts the sheet until
        // the whole field shows (capped at the sheet's tallest).
        let tap = ui.ctx().input(|i| if i.pointer.any_click() { i.pointer.interact_pos() } else { None });
        if let Some(field) = tap.filter(|p| body.contains(*p)).and_then(|p| behavior.history.field_rect_at(p)) {
            let need = field.bottom() + SHEET_LIFT_MARGIN - body.bottom();
            if need > 0.0 {
                sheet.height = Some((rect.height() + need).min(area * SHEET_MAX_SHARE));
                ui.ctx().request_repaint();
            }
        }
    }
}

/// The room a lifted sheet leaves under the tapped field.
const SHEET_LIFT_MARGIN: f32 = 12.0;

/// The same panel contents render over the viewport; only the frame differs.
pub(crate) fn mobile_panel(ctx: &egui::Context, id: egui::Id, rect: egui::Rect, contents: impl FnOnce(&mut egui::Ui)) {
    let base = ctx.global_style().visuals.panel_fill;
    let fill = egui::Color32::from_rgba_unmultiplied(base.r(), base.g(), base.b(), 188);
    egui::Area::new(id).order(egui::Order::Middle).fixed_pos(rect.min).default_size(rect.size()).movable(false)
        .show(ctx, |ui| {
            egui::Frame::new().fill(fill).corner_radius(6.0).inner_margin(6.0).show(ui, |ui| {
                ui.set_min_size(rect.size() - egui::vec2(12.0, 12.0));
                ui.set_max_size(rect.size() - egui::vec2(12.0, 12.0));
                // The owning frame paints the translucent background once;
                // existing pane renderers otherwise paint their normal opaque fill.
                ui.style_mut().visuals.panel_fill = egui::Color32::TRANSPARENT;
                contents(ui);
            });
        });
}

pub struct DockState {
    tree: Tree<PaneKind>,
    plugin_ids: Vec<String>,
    /// Set by [`DockBehavior::on_edit`] when the user drags / resizes a tile;
    /// drained in [`DockState::ui`] to persist the new layout. A workbench
    /// switch never sets it: visibility is derived per frame, not stored state.
    /// The eCAD door does, on the frame one of its notes flips.
    dirty: bool,
    /// Per-pane `(kind, visible, rendered-this-frame)` from the last `ui()`, in
    /// TAB-STRIP order (a depth-first walk of the tree, so the published list's
    /// indices are stable between runs) — the source for the `__brepDock`
    /// verifier global. EVERY pane is listed, always:
    /// `visible` is false for one the active workbench does not claim (it keeps
    /// its place in the tree), and `rendered` is false for a pane sitting behind
    /// an inactive tab (egui_tiles skips its `pane_ui`), so an e2e script knows
    /// to switch workbench and/or activate that tab before asserting on its
    /// widgets.
    snapshot: Vec<(PaneKind, bool, bool)>,
    /// Last frame's [`DialogTargets`], or `None` before the first read — the
    /// baseline [`Self::surface_opened_dialogs`] diffs against.
    dialogs: Option<DialogTargets>,
    /// `(document, whether it declares connection points)` as of last frame —
    /// the baseline for the QUALIFY pane's door ([`Self::surface_declared_ports`]).
    ports: Option<(u64, bool)>,
    /// `(document, workbench id, whether the door notes)` as of last frame —
    /// the baseline for the eCAD workbenches' door ([`Self::surface_ecad_pane`]).
    ecad_entry: Option<(u64, String, Noting)>,
    /// The eCAD panes the user put another tab in front of, the last frame
    /// they were their workbench's own pane on screen. The door leaves these
    /// behind on the next entry: the user's choice, not the door's. Saved with
    /// the layout, so a restart remembers it too.
    ecad_declined: Vec<PaneKind>,
    /// The Instructions door ([`Self::arrange_instructions`]) has run on this
    /// layout: it runs once. Saved with the layout.
    instructions_arranged: bool,
    mobile: CompactDock,
}

/// Whether the eCAD door takes notes this frame ([`DockState::surface_ecad_pane`]).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Noting {
    /// No eCAD pane is its workbench's own on screen.
    Off,
    /// The pane came on screen without an entry — the first frame, or a
    /// document switch — with this front state. Nothing the user chose, so no
    /// note, until the front state changes under the user's hand.
    Baseline(bool),
    /// After a real entry, or a front-tab change since the baseline.
    Live,
}

/// The field of the saved layout that carries [`DockState`]'s eCAD door notes.
const ECAD_DECLINED_KEY: &str = "brepEcadDeclined";
/// The layout-file key of the Instructions door's note ([`DockState::arrange_instructions`]).
const INSTRUCTIONS_ARRANGED_KEY: &str = "brepInstructionsArranged";

/// The disjoint `&mut` borrows the dock needs to draw a frame — assembled by the
/// shell from `BrepApp`'s fields (all distinct, so the borrow checker allows it).
pub struct DockContext<'a> {
    /// The open documents. The dock reaches the ACTIVE engine through
    /// `docs.engine_mut()` — a borrow of one FIELD, so it still composes with
    /// the disjoint panel borrows beside it (see `crate::document`).
    pub docs: &'a mut Documents,
    pub plugins: &'a mut crate::plugins::PluginsPanel,
    pub viewport: &'a mut Viewport,
    pub history: &'a mut HistoryPanel,
    pub bom: &'a mut BomPanel,
    pub assembly_constraints: &'a mut AssemblyConstraintsPanel,
    pub wire_harness: &'a mut WireHarnessPanel,
    pub pmi: &'a mut PmiPanel,
    pub sheets: &'a mut SheetsPanel,
    pub scene: &'a mut ScenePanel,
    pub expressions: &'a mut ExpressionsPanel,
    pub qualify: &'a mut QualifyPanel,
    pub family_table: &'a mut FamilyTableEditor,
    pub update_components: &'a mut UpdateComponents,
    pub model_store: &'a dyn ModelStore,
    /// Every PLM panel ([`crate::panels::plm_host`]); drawn only in a PLM session.
    pub plm: &'a mut crate::panels::plm_host::PlmHost,
    /// The CAM browser tree (the CAM workbench's pane).
    pub cam: &'a mut CamPanel,
    /// The Instructions workbench's pane.
    pub instructions: &'a mut crate::panels::instructions::InstructionsPanel,
    /// The Instructions workbench's player.
    pub instructions_player: &'a mut crate::panels::instructions_player::InstructionsPlayerPanel,
    /// The Simulation workbench's pane.
    pub simulation: &'a mut crate::panels::simulation::SimulationPanel,
}

/// What a dock frame hands back to the shell — the SAME cross-panel requests the
/// old left-panel closure bubbled out (borrows inside prevent acting there).
#[derive(Default)]
pub struct DockOutcome {
    /// The ACOMP palette pick asked to open the component-selector modal.
    pub insert_component_requested: bool,
    /// A structure-tree Edit asked to expand this feature in the history tree.
    pub feature_focus: Option<String>,
    /// Structure-tree row interactions (Move / Edit-in-place / Open Part).
    /// A document-level component flow a pane's row menu asked for (the BOM's;
    /// the engine-mutating half already ran in the shared dispatcher).
    pub component_request: Option<ComponentActionRequest>,
    pub save_file: Option<super::file::SaveRequest>,
    /// What the DOCUMENT TAB STRIP inside the viewport tile was clicked for —
    /// acted on by the shell, which owns the unsaved-changes prompt (close) and
    /// the shared-panel reset (activate).
    pub document_tabs: TabsOutcome,
}

impl DockState {
    /// Load the persisted layout (reconciled against the current pane set), or
    /// fall back to the default layout.
    pub fn new(store: &dyn ModelStore) -> Self {
        let saved = store
            .read(DOCK_LAYOUT_KEY)
            .and_then(|json| serde_json::from_str::<serde_json::Value>(&json).ok());
        // The eCAD door's notes ride in the layout file, beside the tree's own
        // fields ([`Self::save`]); a file from before them has none.
        let ecad_declined = saved
            .as_ref()
            .and_then(|json| json.get(ECAD_DECLINED_KEY))
            .and_then(|notes| serde_json::from_value::<Vec<PaneKind>>(notes.clone()).ok())
            .unwrap_or_default();
        let plugin_ids = saved.as_ref().and_then(|v| v.get("brepPluginIds")).and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or_default();
        let instructions_arranged = saved.as_ref().and_then(|v| v.get(INSTRUCTIONS_ARRANGED_KEY)).and_then(serde_json::Value::as_bool).unwrap_or(false);
        let tree = saved
            .and_then(|json| serde_json::from_value::<Tree<PaneKind>>(json).ok())
            .and_then(salvage)
            .unwrap_or_else(default_tree);
        Self {
            tree,
            plugin_ids,
            dirty: false,
            snapshot: Vec::new(),
            dialogs: None,
            ports: None,
            ecad_entry: None,
            ecad_declined,
            instructions_arranged,
            mobile: CompactDock::default(),
        }
    }

    /// Draw the dock tree, delegating each visible pane to its panel's `show`.
    /// Applies workbench visibility first, then persists if the user re-laid it.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: DockContext<'_>) -> DockOutcome {
        ctx.plugins.clear_panel_hits();
        let wb = ctx.docs.engine().settings.workbench.clone();
        // Visibility is asked of the workbench AND the document, so it is
        // computed here, before the behavior takes `&mut docs`.
        // A Work part edited in place keeps the ASSEMBLY's BOM on screen under
        // the part's Modeling tools: it is the product structure being edited.
        let forced = ctx.docs.work_part_in_place().then_some(PaneKind::Bom);
        self.apply_workbench_visibility(&wb, &workbench::ButtonState::of(ctx.docs.engine()), forced);
        self.sync_plugin_panes(ctx.docs.engine());
        // The QUALIFY pane's door, run right after the visibility pass and for
        // the same reason the dialog door runs where it does: a pane that was
        // hidden a moment ago cannot be surfaced until the pass has let it back
        // in, and `show_pane` would rightly no-op. This is the watcher shape,
        // not a setter — every way a part comes to declare its first connection
        // point is covered (the Wire harness button, the KiCad import, a symbol
        // pin, an undo that brings the block back) without a line in any of them.
        self.surface_declared_ports(
            ctx.docs.active_id(),
            workbench::declares_connection_points(&workbench::ButtonState::of(ctx.docs.engine())),
            &wb,
        );
        self.surface_ecad_pane(ctx.docs.active_id(), &wb);
        self.arrange_instructions(&wb, ctx.docs.engine().is_instructions());
        // One tab per open model, active tab = active model. Must run BEFORE the
        // draw so a document opened or closed last frame is already reflected in
        // the bar the user is about to see.
        if self.sync_document_panes(ctx.docs) {
            self.dirty = true;
        }
        // Restore the group's exclusivity, so a pane the user dropped in there
        // last frame never gets a second frame among the document tabs.
        if self.evict_foreign_panes_from_document_group() {
            self.dirty = true;
        }

        // Snapshot the document identity before the behavior takes `&mut docs`,
        // so the post-draw tab-click read has something to compare against.
        let active_id = ctx.docs.active_id();
        let document_ids: Vec<u64> = ctx.docs.iter().map(|d| d.id()).collect();

        let documents = self.document_group();
        let compact = crate::viewport::touch::compact(ui.ctx());
        // The phone's sheet carries the open form (A1): the drawer never shows
        // the History pane beside it (one pane, drawn once).
        let (sheet_form, form_opens) = ctx.history.form_open();
        let sheet_on = compact && sheet_form.is_some() && crate::viewport::touch::phone(ui.ctx());
        if sheet_on {
            if form_opens != self.mobile.sheet.form_opens {
                self.mobile.sheet.form_opens = form_opens;
                self.mobile.sheet.peek = false;
            }
            if self.mobile.open && self.mobile.pane == Some(PaneKind::History) {
                // The History tab (or a request to show it) brings the sheet up.
                self.mobile.open = false;
                self.mobile.sheet.peek = false;
            }
        }
        // A peek request waits for the sheet (the form it asks about may
        // open on this frame, after the dock drew).
        if take_sheet_peek(ui.ctx(), sheet_on) {
            self.mobile.sheet.peek = true;
        }
        self.mobile.sheet.rect = None;
        self.mobile.bar = None;
        let ecad_editor = workbench::ecad::Target::of_workbench(&wb).is_some();
        let bar_wanted = compact
            && !ecad_editor
            && sheet_form.is_none()
            && !ctx.docs.engine().any_sketch_mode()
            && (crate::document::is_part_workbench(&wb) || crate::workbench::resolve(&wb).id == "assembly");
        ctx.viewport.set_chrome_obscured(compact && self.mobile.open);
        self.mobile.active = compact;
        self.mobile.hits.clear();
        if !compact { apply_side_floor(&mut self.tree, documents, ui.ctx().content_rect().width()); }
        let available: Vec<PaneKind> = self.panes_in_layout_order().into_iter()
            .filter(|(id, kind)| self.tree.tiles.is_visible(*id) && !matches!(kind, PaneKind::Document(_)))
            .map(|(_, kind)| kind).collect();

        let store = ctx.model_store;
        let mut behavior = DockBehavior::new(ctx);
        behavior.touch = crate::viewport::touch::enabled(ui.ctx());
        behavior.plugin_ids = self.plugin_ids.clone();
        behavior.tab_title_spacing = behavior.tab_title_spacing(ui.visuals());
        if compact {
            // Mobile draws the active document directly; the shared document
            // menu replaces the desktop tab bar without rewriting its tree.
            // With the phone's sheet up, the document takes the part above it.
            let area = ui.available_rect_before_wrap();
            let sheet_h = sheet_on.then(|| self.mobile.sheet.height_in(area.height()));
            // The bar is reserved only while something draws in it (the
            // integrator: it never sits empty): modeling a part or an
            // assembly, no form open (a phone's sheet replaces it), not
            // sketching. Selecting never changes that, so the camera holds.
            let bar_h = bar_wanted.then_some(MOBILE_BAR_H);
            let document_rect = match sheet_h.or(bar_h) {
                Some(h) => egui::Rect::from_min_max(area.min, egui::pos2(area.right(), area.bottom() - h)),
                None => area,
            };
            if let Some(h) = bar_h {
                let bar = egui::Rect::from_min_max(egui::pos2(area.left(), area.bottom() - h), area.max);
                ui.painter().rect_filled(bar, 0.0, ui.visuals().panel_fill);
                ui.painter().hline(bar.x_range(), bar.top(), egui::Stroke::new(1.0, crate::theme::Theme::of(ui).colors.border_subtle));
                self.mobile.bar = Some(bar);
            } else {
                self.mobile.bar = None;
            }
            if let Some(id) = self.tree.tiles.iter().find_map(|(id, tile)| matches!(tile, Tile::Pane(PaneKind::Document(doc)) if *doc == active_id).then_some(*id)) {
                let mut pane = PaneKind::Document(active_id);
                ui.scope_builder(egui::UiBuilder::new().max_rect(document_rect), |ui| {
                    let _ = behavior.pane_ui(ui, id, &mut pane);
                });
            }
            if let Some(h) = sheet_h {
                let rect = egui::Rect::from_min_max(egui::pos2(area.left(), area.bottom() - h), area.max);
                if let Some(id) = self.tree.tiles.iter().find_map(|(id, tile)| matches!(tile, Tile::Pane(PaneKind::History)).then_some(*id)) {
                    sheet_ui(ui, rect, area.height(), &mut self.mobile.sheet, &mut self.mobile.hits, &mut behavior, id);
                }
                self.mobile.sheet.rect = Some(rect);
            }
            let view = behavior.viewport.last_rect().unwrap_or(ui.max_rect());
            let mut pane = self.mobile.pane.filter(|p| available.contains(p))
                .or_else(|| available.first().copied()).unwrap_or(PaneKind::History);
            // A rail taller than the view runs on down through the bar, whose
            // contents then start right of it (the tabs keep master's room).
            let rail = match self.mobile.bar {
                Some(bar) if self.mobile.rail_need + 8.0 > view.height() => {
                    self.mobile.bar = Some(bar.with_min_x(bar.left() + RAIL_W));
                    view.with_max_y(bar.bottom())
                }
                _ => view,
            };
            let need = mobile_tabs(ui.ctx(), rail, &available, &mut pane, &mut self.mobile.open, &mut self.mobile.hits);
            if (need - self.mobile.rail_need).abs() > 0.5 {
                self.mobile.rail_need = need;
                ui.ctx().request_repaint();
            }
            self.mobile.pane = Some(pane);
            if sheet_on && self.mobile.open && pane == PaneKind::History {
                // The sheet is the History pane on a phone: its tab opens the
                // sheet, never a second copy of the pane in the drawer.
                self.mobile.open = false;
                self.mobile.sheet.peek = false;
                ui.ctx().request_repaint();
            }
            if self.mobile.open {
                let panel = egui::Rect::from_min_size(view.left_top() + egui::vec2(52.0, 4.0),
                    egui::vec2((view.width() - 60.0).min(400.0).max(100.0), (view.height() - 8.0).max(100.0)));
                mobile_panel(ui.ctx(), egui::Id::new("brep-mobile-panels"), panel, |ui| {
                    if let Some(id) = self.tree.tiles.iter().find_map(|(id, tile)| matches!(tile, Tile::Pane(k) if *k == pane).then_some(*id)) {
                        let _ = behavior.pane_ui(ui, id, &mut pane);
                    }
                });
            }
        } else {
            self.tree.ui(&mut behavior, ui);
        }

        // A tab CLICK shows up as egui_tiles' own active tab disagreeing with
        // `Documents`; the shell resolves it by activating that document.
        if !compact { behavior.document_tabs.activate = self.tab_bar_selection(active_id, &document_ids); }

        let outcome = DockOutcome {
            insert_component_requested: behavior.insert_component_requested,
            feature_focus: behavior.feature_focus.take(),
            component_request: behavior.component_request.take(),
            save_file: behavior.save_file.take(),
            document_tabs: std::mem::take(&mut behavior.document_tabs),
        };
        if behavior.layout_changed && !compact {
            self.dirty = true;
        }
        let rendered = std::mem::take(&mut behavior.rendered);
        // A pane egui_tiles skipped — behind another tab, or hidden by the
        // workbench — ran no `show`, so nothing cleared its rects and last
        // draw's would be published again: live keys over whatever pane is on
        // screen there now.
        behavior.retract_undrawn(&rendered);
        drop(behavior);

        // Snapshot for the `__brepDock` verifier global, in TAB-STRIP order: a
        // depth-first walk from the root, not `Tiles::iter`, which walks a
        // HashMap and would hand the verifier a list whose indices move
        // between runs — an unassertable published blob.
        self.snapshot = self
            .panes_in_layout_order()
            .into_iter()
            .map(|(id, kind)| (kind, self.tree.tiles.is_visible(id), rendered.contains(&kind)))
            .collect();

        // Persist the layout, but DEBOUNCED: `on_edit` fires every frame while a
        // tile is being drag-resized (the shares change per mouse-move), so only
        // serialize once the pointer is released — mirrors how the shell defers
        // `applied_ui_scale`. A dirty flag set mid-drag simply waits for release.
        if self.dirty && !ui.ctx().input(|i| i.pointer.any_down()) {
            self.save(store);
            self.dirty = false;
        }
        outcome
    }

    /// For a frame the dock is NOT drawn (sketch mode, reference selection):
    /// no side pane is on screen, so none may keep publishing rects.
    pub fn retract_all(ctx: DockContext<'_>) {
        ctx.plugins.clear_panel_hits();
        DockBehavior::new(ctx).retract_undrawn(&[]);
    }

    /// The `__brepDock` verifier global:
    /// `{active, panes:[{kind,visible,activeTab,rendered}]}`. `active` is whether
    /// the dock owns the layout right now (false in sketch / ref-select mode,
    /// where the shell draws the viewport directly). When inactive, no side pane
    /// is rendered — the caller passes `active=false`.
    ///
    /// `activeTab` is read from the TREE as it stands now, not from the draw
    /// snapshot, so a tab the dialog door brought forward this frame is already
    /// true here — that is the difference between a script that can assert on
    /// the door and one that has to pump a frame and hope. `rendered` stays the
    /// snapshot's: it answers "were this pane's rects published", which is
    /// necessarily last draw's answer.
    #[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
    pub fn state_json(&self, active: bool) -> String {
        let panes: Vec<serde_json::Value> = self
            .snapshot
            .iter()
            .map(|(kind, visible, rendered)| {
                let mut pane = serde_json::json!({
                    "kind": format!("{kind:?}"),
                    "visible": visible,
                    "activeTab": self.find_pane(*kind).is_some_and(|id| self.tab_active(id)),
                    "rendered": active && *rendered,
                });
                if let PaneKind::Plugin(index) = kind {
                    pane["pluginId"] = serde_json::json!(self.plugin_ids.get(*index as usize));
                }
                pane
            })
            .collect();
        serde_json::json!({ "active": active, "panes": panes }).to_string()
    }

    pub(crate) fn mobile_drawer_open(&self) -> bool { self.mobile.active && self.mobile.open }
    /// Where the phone's sheet drew this frame (mobile editing A1).
    #[allow(dead_code)]
    pub(crate) fn mobile_sheet_rect(&self) -> Option<egui::Rect> { self.mobile.sheet.rect }
    /// The touch layout's bottom bar this frame (mobile editing A2).
    pub(crate) fn mobile_bar_rect(&self) -> Option<egui::Rect> { self.mobile.bar.filter(|_| self.mobile.active) }
    pub(crate) fn toggle_mobile_drawer(&mut self) { self.mobile.open = !self.mobile.open; }

    pub(crate) fn mobile_state_json(&self) -> String {
        let rects: serde_json::Value = serde_json::from_str(&crate::automation::hit_rects::hits_json(self.mobile.hits.iter())).unwrap_or_default();
        let sheet = self.mobile.sheet.rect.map(|rect| serde_json::json!({
            "peek": self.mobile.sheet.peek, "rect": [rect.left(), rect.top(), rect.width(), rect.height()],
        }));
        let bar = self.mobile.bar.map(|rect| [rect.left(), rect.top(), rect.width(), rect.height()]);
        serde_json::json!({"compact": self.mobile.active, "open": self.mobile.open, "pane": self.mobile.pane.map(|pane| pane.title()), "rects": rects, "sheet": sheet, "bar": bar}).to_string()
    }

    /// Whether tile `id` is the tab its tab group would draw — for EVERY tab
    /// container between it and the root, so a pane tabbed inside a tabbed
    /// container answers honestly.
    ///
    /// Asks `Tabs::next_active` rather than reading `Tabs::active` directly:
    /// that is the same function egui_tiles' layout calls, so an `active` that
    /// is unset or points at a hidden sibling resolves to the child the layout
    /// will really draw instead of to a stale id.
    fn tab_active(&self, id: TileId) -> bool {
        let mut child = id;
        while let Some(parent) = self.tree.tiles.parent_of(child) {
            if let Some(Tile::Container(Container::Tabs(tabs))) = self.tree.tiles.get(parent) {
                if tabs.next_active(&self.tree.tiles) != Some(child) {
                    return false;
                }
            }
            child = parent;
        }
        true
    }

    /// Surface the pane of `kind` — make it the ACTIVE tab in its tab group so a
    /// pane sitting behind another tab becomes visible. No-op if it is already
    /// active. Used to bring the History tab forward when a feature is added (a
    /// context-bar create can happen while another side tab is showing), so the
    /// new row is actually seen (`app.rs`, paired with `history.focus_feature`).
    ///
    /// A pane the active WORKBENCH hides is left alone. Activating its tab would
    /// not show it — `Tabs::ensure_active` moves `active` back to a VISIBLE tab
    /// during layout — but it would drag the user off whatever tab they were on
    /// and onto the first visible one, which is worse than doing nothing. Every
    /// caller today is already gated on the workbench that claims the pane, and
    /// the automation entry point refuses the call outright rather than no-op'ing
    /// (see `automation::cmd_shell::show_pane`); this keeps a future one honest.
    pub fn show_pane(&mut self, kind: PaneKind) {
        match self.find_pane(kind) {
            Some(id) if self.tree.tiles.is_visible(id) => {}
            _ => return,
        }
        if self.mobile.active {
            self.mobile.pane = Some(kind);
            self.mobile.open = true;
        }
        self.tree
            .make_active(|_id, tile| matches!(tile, Tile::Pane(k) if *k == kind));
    }

    /// Whether `kind`'s pane is in the tree and not hidden by the workbench.
    fn pane_shown(&self, kind: PaneKind) -> bool {
        self.find_pane(kind).is_some_and(|id| self.tree.tiles.is_visible(id))
    }

    /// **The dialog door's dock half.** Bring the host pane's tab forward for
    /// every dynamically generated dialog that opened since the last call.
    ///
    /// Called once per frame by the shell with this frame's
    /// [`DialogTargets`]. A target that went from closed to open, from one
    /// subject to another, or that was RE-opened on the subject it already had
    /// (its open count moved), is a dialog the user just opened — its pane gets
    /// [`Self::show_pane`], which is a no-op when that tab is already in front.
    /// A target that CLOSED, or that never moved, surfaces nothing: the user's
    /// tab is theirs.
    ///
    /// A DOCUMENT SWITCH re-baselines and surfaces nothing. Each document has
    /// its own engine, so switching from a document with nothing open to one
    /// with an annotation form open would otherwise read as an open and yank
    /// the user to the PMI tab for a form they opened in another model.
    ///
    /// One consequence worth knowing: the CONSTRAINT open flag is part of the
    /// SAVED DOCUMENT (the kernel persists it per constraint), so opening a
    /// document that was saved with a constraint's dialog open surfaces the
    /// Constraints tab — a load into the same document is not a switch, so it
    /// reads as an open, which is the honest answer for a document that really
    /// does have a dialog open. The other three targets are engine state and
    /// never come back from a file.
    ///
    /// A pane the active WORKBENCH hides is left alone by `show_pane` (see its
    /// doc comment). The openers that can reach that case are the ungated ones
    /// — a viewport PMI label double click or constraint label click, a sheet-canvas click, and the
    /// automation adds — and what the user sees then is nothing: the form is
    /// open in state, its pane is not in this workbench, and dragging them onto
    /// some other visible tab instead would be worse than doing nothing. The
    /// panel-, context-bar- and toolbar-driven openers are all gated on the
    /// workbench that claims the pane, so they cannot reach it.
    pub fn surface_opened_dialogs(&mut self, current: DialogTargets) {
        let Some(previous) = self.dialogs.replace(current.clone()) else {
            return;
        };
        if previous.document != current.document {
            return;
        }
        // An exploded view's step is edited in the Constraints pane where that
        // pane is shown (Assembly, Wire harness, All) as well as in PMI's
        // tree, which Assembly shows too. The step opens where the user is
        // working: PMI stays in front when it already is, and otherwise the
        // Constraints pane — the exploded view's home — is the host, so adding
        // or picking a step there never buries its own section under PMI.
        let pmi_host = if current.pmi_exploded_step
            && self.pane_shown(PaneKind::AssemblyConstraints)
            && !self.find_pane(PaneKind::Pmi).is_some_and(|id| self.tree.tiles.is_visible(id) && self.tab_active(id))
        {
            PaneKind::AssemblyConstraints
        } else {
            PaneKind::Pmi
        };
        for (current, previous, host) in [
            (&current.feature, &previous.feature, PaneKind::History),
            (&current.pmi, &previous.pmi, pmi_host),
            (&current.constraint, &previous.constraint, PaneKind::AssemblyConstraints),
            (&current.sheet, &previous.sheet, PaneKind::Sheets),
        ] {
            // `is_some()` is what makes this "opened" and not merely "changed":
            // a form CLOSING moves the target too, and must move no tab. The
            // pair moves on a new subject OR on a re-open of the same one.
            if current.0.is_some() && current != previous {
                self.show_pane(host);
            }
        }
    }

    /// Bring the Qualify pane forward for a document that has just BEGUN
    /// declaring connection points — the moment its pane exists at all.
    ///
    /// Diffed like the dialog door: only a false→true step surfaces, so a part
    /// that has declared points all along never drags the user off their tab,
    /// and losing the last point (which closes the pane) surfaces nothing. A
    /// DOCUMENT SWITCH re-baselines rather than surfacing, for the same reason
    /// it does there: another model's ports are not something this user just did.
    ///
    /// **Not in Symbol or Pads.** There the first connection point is the first
    /// PIN or PAD the user places, and they are placing it with the Inspector in
    /// front — the eCAD door put it there, and it is the pane that shows the pin
    /// just placed. Jumping to Qualify on that one click (and on no later one)
    /// took the user off the pane they were working in; the Qualify tab still
    /// appears in the strip beside it. The baseline moves all the same, so
    /// leaving for 3D afterwards surfaces nothing either: the points were not
    /// declared there.
    fn surface_declared_ports(&mut self, document: u64, declares: bool, wb: &str) {
        let previous = self.ports.replace((document, declares));
        let authoring = matches!(
            workbench::ecad::Target::of_workbench(wb),
            Some(workbench::ecad::Target::Symbol | workbench::ecad::Target::Pads)
        );
        if previous == Some((document, false)) && declares && !authoring {
            self.show_pane(PaneKind::Qualify);
        }
    }

    /// **The eCAD workbenches' door.** Entering Diagram or PCB brings
    /// **Assembly parts** to the front of its tab group, and entering Symbol or
    /// Pads brings the **Inspector** (the only pane either claims) — so a first
    /// run lands on the pane the canvas tells the user to use, not on History.
    ///
    /// # The rule for a user who picks another tab on purpose
    ///
    /// **The pane comes back the way you left it.** While a workbench's own
    /// pane is on screen, the door notes every frame whether it is the tab in
    /// front. If the user put another tab (History, Scene…) in front of it and
    /// left the workbench like that, the next entry leaves their tab alone; if
    /// they left with the pane in front, or never entered before, it is brought
    /// forward. So a user who wants History beside the board picks it once, not
    /// on every return, and a user who never touches the tabs always lands on
    /// the parts. Bringing the pane back by hand clears the note.
    ///
    /// **Nor over Qualify.** Its jump row (Symbol, Pads, 3D) switches
    /// workbench from inside the pane, so an entry made with Qualify in front
    /// is made by a user working in Qualify, who is left there.
    ///
    /// Only an ENTRY moves a tab: a frame whose workbench did not change does
    /// nothing, and neither does a switch between two workbenches that share the
    /// pane (Diagram ↔ PCB, Symbol ↔ Pads), where the pane never left the
    /// screen. Like the other doors, the first frame and a DOCUMENT switch only
    /// re-baseline: the saved layout's front tab, and another model's workbench,
    /// are not something the user just did. The notes are saved with the
    /// layout: a user who left PCB on History and quit comes back to History.
    ///
    /// So a baseline takes no NOTE either. An app that starts in PCB with
    /// History in front has made no choice; noting "declined" there would keep
    /// the parts behind History on every later entry with nobody having picked
    /// that. Notes start at the first real entry, or at the first frame the
    /// front tab changes after a baseline — a click in the tab strip, which is
    /// a choice.
    fn surface_ecad_pane(&mut self, document: u64, wb: &str) {
        let own = |wb: &str| match workbench::ecad::Target::of_workbench(wb) {
            Some(workbench::ecad::Target::Pcb) => Some(PaneKind::EcadLibrary),
            Some(workbench::ecad::Target::Symbol | workbench::ecad::Target::Pads) => Some(PaneKind::EcadInspector),
            None => None,
        };
        let previous = self.ecad_entry.take();
        let Some(pane) = own(wb) else {
            self.ecad_entry = Some((document, wb.to_string(), Noting::Off));
            return;
        };
        let same_document = matches!(&previous, Some((d, ..)) if *d == document);
        let entered = same_document && matches!(&previous, Some((_, before, _)) if own(before) != Some(pane));
        if entered && !self.ecad_declined.contains(&pane) && self.front_beside(pane) != Some(PaneKind::Qualify) {
            self.show_pane(pane);
        }
        // Noted after the door acts, so the entry frame reads its own result.
        let in_front = self.find_pane(pane).is_some_and(|id| self.tree.tiles.is_visible(id) && self.tab_active(id));
        let noting = match previous {
            _ if entered => Noting::Live,
            Some((_, _, Noting::Baseline(was))) if same_document => match was == in_front {
                true => Noting::Baseline(was),
                false => Noting::Live,
            },
            Some((_, _, noting)) if same_document => noting,
            _ => Noting::Baseline(in_front),
        };
        self.ecad_entry = Some((document, wb.to_string(), noting));
        if noting != Noting::Live {
            return;
        }
        if self.ecad_declined.contains(&pane) == in_front {
            // The note flips: the layout file carries it, so write it out.
            self.dirty = true;
        }
        self.ecad_declined.retain(|kind| *kind != pane);
        if !in_front {
            self.ecad_declined.push(pane);
        }
    }

    /// **The Instructions door.** The first time instructions are open in the
    /// Instructions workbench, the Instructions pane leaves the side strip for
    /// a column of its own between the strip and the viewport (a wider share
    /// than the strip: its action rows need the room), and the BOM
    /// comes to the front of the strip: a BOM row then drags into a step over
    /// a short move with both on screen. The one structural move a workbench
    /// makes, and it is made ONCE per layout (the note is saved with it): a
    /// user who tabs the two back together keeps them so, and a layout where
    /// they are already apart is noted as done and left alone.
    fn arrange_instructions(&mut self, wb: &str, is_instructions: bool) {
        if self.instructions_arranged || wb != workbench::instructions::INSTRUCTIONS.id || !is_instructions {
            return;
        }
        let (Some(pane), Some(bom), Some(root)) = (self.find_pane(PaneKind::Instructions), self.find_pane(PaneKind::Bom), self.tree.root()) else {
            return;
        };
        let strip = self.tree.tiles.parent_of(pane);
        let tabbed_together = strip.is_some()
            && self.tree.tiles.parent_of(bom) == strip
            && matches!(strip.and_then(|s| self.tree.tiles.get(s)), Some(Tile::Container(Container::Tabs(_))));
        let root_is_row = matches!(self.tree.tiles.get(root), Some(Tile::Container(Container::Linear(linear))) if linear.dir == egui_tiles::LinearDir::Horizontal);
        if tabbed_together && root_is_row {
            self.tree.move_tile_to_container(pane, root, 1, true);
            if let Some(Tile::Container(Container::Linear(linear))) = self.tree.tiles.get_mut(root) {
                let children = linear.children.clone();
                for (child, share) in children.iter().zip([0.25, 0.30, 0.45]) {
                    linear.shares.set_share(*child, share);
                }
            }
            self.show_pane(PaneKind::Bom);
        }
        self.instructions_arranged = true;
        self.dirty = true;
    }

    /// The pane in front of the tab group `kind` sits in (itself when it is in
    /// front), as the layout would resolve it; `None` for a pane not in a tab
    /// group.
    fn front_beside(&self, kind: PaneKind) -> Option<PaneKind> {
        let id = self.find_pane(kind)?;
        let parent = self.tree.tiles.parent_of(id)?;
        let Some(Tile::Container(Container::Tabs(tabs))) = self.tree.tiles.get(parent) else {
            return None;
        };
        match self.tree.tiles.get(tabs.next_active(&self.tree.tiles)?) {
            Some(Tile::Pane(front)) => Some(*front),
            _ => None,
        }
    }

    /// Point the tree's VISIBILITY at the active workbench — the only thing
    /// selecting a workbench is allowed to change about the dock.
    ///
    /// Every pane stays exactly where the user put it; one the active workbench
    /// does not claim is merely hidden. Hiding is PROPAGATED up: a container
    /// whose every child ends up hidden is hidden too, so a claimed pane parked
    /// in its own split leaves behind neither an empty tab bar nor a dead strip
    /// of layout — which is what an earlier revision removed panes structurally
    /// to avoid, at the cost of forgetting their position on every switch.
    ///
    /// Runs EVERY frame rather than on workbench change, because a drag can
    /// create the very container that now needs hiding (drop the Constraints
    /// pane into its own split, then switch to Modeling). It is a walk of a
    /// tree with a dozen nodes, and it sets no dirty flag: visibility is
    /// derived from the workbench, never persisted state.
    fn apply_workbench_visibility(&mut self, wb: &str, panels: &workbench::ButtonState, forced: Option<PaneKind>) {
        let Some(root) = self.tree.root() else {
            return;
        };
        self.refresh_visibility(root, wb, panels, forced);
        // The root is what the dock draws into: it shows even in the degenerate
        // case where the workbench claims none of what is in it.
        self.tree.tiles.set_visible(root, true);
    }

    /// The post-order half of [`Self::apply_workbench_visibility`]: set `id`'s
    /// visibility and answer whether its subtree has anything left to show.
    fn refresh_visibility(&mut self, id: TileId, wb: &str, panels: &workbench::ButtonState, forced: Option<PaneKind>) -> bool {
        let visible = match self.tree.tiles.get(id) {
            Some(Tile::Pane(kind)) => forced == Some(*kind) || kind.visible_in(wb, panels),
            // `children_vec` first: the recursion needs `&mut tiles` back.
            // `|=` on `bool` does not short-circuit, so every child is visited
            // (each one has its OWN visibility to set, not just a vote here).
            Some(Tile::Container(container)) => {
                let mut any = false;
                for child in container.children_vec() {
                    any |= self.refresh_visibility(child, wb, panels, forced);
                }
                any
            }
            None => return false,
        };
        self.tree.tiles.set_visible(id, visible);
        visible
    }

    /// Every pane in the tree, in LAYOUT order: the order a depth-first walk
    /// from the root meets them, which for a tab group is its tab-strip order
    /// left to right. Deterministic, unlike `Tiles::iter`.
    fn panes_in_layout_order(&self) -> Vec<(TileId, PaneKind)> {
        let mut out = Vec::new();
        if let Some(root) = self.tree.root() {
            self.collect_panes(root, &mut out);
        }
        out
    }

    /// The recursive half of [`Self::panes_in_layout_order`].
    fn collect_panes(&self, id: TileId, out: &mut Vec<(TileId, PaneKind)>) {
        match self.tree.tiles.get(id) {
            Some(Tile::Pane(kind)) => out.push((id, *kind)),
            Some(Tile::Container(container)) => {
                for child in container.children() {
                    self.collect_panes(*child, out);
                }
            }
            None => {}
        }
    }

    /// The tile id of the pane of `kind`, if present.
    fn find_pane(&self, kind: PaneKind) -> Option<TileId> {
        self.tree.tiles.iter().find_map(|(id, tile)| match tile {
            Tile::Pane(k) if *k == kind => Some(*id),
            _ => None,
        })
    }

    /// The DOCUMENT GROUP: the `Tabs` container whose tab bar is the model
    /// switcher. Identified by content — the container holding document panes —
    /// so it survives the user re-docking it anywhere in the tree.
    fn document_group(&self) -> Option<TileId> {
        let pane = self.tree.tiles.iter().find_map(|(id, tile)| {
            matches!(tile, Tile::Pane(PaneKind::Document(_))).then_some(*id)
        })?;
        let parent = self.tree.tiles.parent_of(pane)?;
        matches!(self.tree.tiles.get(parent), Some(Tile::Container(Container::Tabs(_))))
            .then_some(parent)
    }

    /// Match the document panes to the OPEN DOCUMENTS: one pane per document, in
    /// the documents' own order, with the active document's pane as the active
    /// tab.
    ///
    /// This is what lets the tab bar be egui_tiles' own rather than a strip drawn
    /// inside a pane. It also absorbs the id problem: `Document` ids are
    /// process-unique, so the panes in a RELOADED layout carry ids from a dead
    /// session. Rather than special-casing that, the pass simply rewrites
    /// whatever it finds onto the live documents — a restored layout keeps its
    /// shape (where the group sits, how wide it is) and gets this session's
    /// documents in it.
    ///
    /// Returns whether the tree changed, so the caller can persist.
    fn sync_document_panes(&mut self, docs: &Documents) -> bool {
        let Some(group) = self.document_group() else {
            return false;
        };
        let wanted: Vec<u64> = docs.iter().map(|d| d.id()).collect();
        let present: Vec<(TileId, u64)> = match self.tree.tiles.get(group) {
            Some(Tile::Container(Container::Tabs(tabs))) => tabs
                .children
                .iter()
                .filter_map(|id| match self.tree.tiles.get(*id) {
                    Some(Tile::Pane(PaneKind::Document(doc))) => Some((*id, *doc)),
                    _ => None,
                })
                .collect(),
            _ => return false,
        };

        let mut changed = false;

        // Re-key the panes we already have onto the wanted documents, in order.
        // A reloaded layout hits this path for every pane; a steady-state frame
        // hits it for none.
        for ((tile, current), want) in present.iter().zip(wanted.iter()) {
            if current != want {
                if let Some(Tile::Pane(kind)) = self.tree.tiles.get_mut(*tile) {
                    *kind = PaneKind::Document(*want);
                    changed = true;
                }
            }
        }

        // Too few panes: a document was opened. Too many: one was closed.
        for want in wanted.iter().skip(present.len()) {
            let tile = self.tree.tiles.insert_pane(PaneKind::Document(*want));
            if let Some(Tile::Container(container)) = self.tree.tiles.get_mut(group) {
                container.add_child(tile);
                changed = true;
            }
        }
        for (tile, _) in present.iter().skip(wanted.len()) {
            self.tree.remove_recursively(*tile);
            changed = true;
        }

        // Point the tab bar at the active document. Done every frame (not only
        // on change) because egui_tiles also moves `active` itself — when a tab
        // is closed, say — and the two must not drift apart.
        let active_id = docs.active_id();
        let active_tile = self.tree.tiles.iter().find_map(|(id, tile)| {
            matches!(tile, Tile::Pane(PaneKind::Document(d)) if *d == active_id).then_some(*id)
        });
        if let (Some(active_tile), Some(Tile::Container(Container::Tabs(tabs)))) =
            (active_tile, self.tree.tiles.get_mut(group))
        {
            if tabs.active != Some(active_tile) {
                tabs.set_active(active_tile);
            }
        }
        changed
    }

    /// Which document the tab bar is currently showing, if it disagrees with
    /// `Documents`. That disagreement is exactly how a TAB CLICK reaches us:
    /// egui_tiles moves its own `active` when the user clicks, and the shell
    /// then activates that document (which `sync_document_panes` will agree with
    /// on the next frame).
    /// Takes an id SNAPSHOT rather than `&Documents` because the live
    /// `Documents` is mutably borrowed by the behavior while the tree draws.
    fn tab_bar_selection(&self, active_id: u64, ids: &[u64]) -> Option<usize> {
        let group = self.document_group()?;
        let Some(Tile::Container(Container::Tabs(tabs))) = self.tree.tiles.get(group) else {
            return None;
        };
        let Some(Tile::Pane(PaneKind::Document(id))) = self.tree.tiles.get(tabs.active?) else {
            return None;
        };
        (*id != active_id).then(|| ids.iter().position(|d| d == id))?
    }

    /// Turf any pane that is not a document out of the DOCUMENT GROUP.
    ///
    /// The group's tab bar must list open models and nothing else. egui_tiles
    /// offers no hook to refuse a drop into a container — `Behavior` can say a
    /// tile is not draggable, which stops a document tab being torn OUT, but
    /// nothing stops a side pane being dropped IN. So the invariant is restored
    /// after the fact instead: a pane dropped in there is moved back to the side
    /// column on the very same frame, before anything is drawn or persisted.
    ///
    /// Returns whether it moved anything, so the caller can persist the layout —
    /// otherwise the eviction would silently repeat on every reload.
    fn evict_foreign_panes_from_document_group(&mut self) -> bool {
        let Some(group) = self.document_group() else {
            return false;
        };
        let intruders: Vec<TileId> = match self.tree.tiles.get(group) {
            Some(Tile::Container(Container::Tabs(tabs))) => tabs
                .children
                .iter()
                .copied()
                .filter(|id| {
                    !matches!(self.tree.tiles.get(*id), Some(Tile::Pane(PaneKind::Document(_))))
                })
                .collect(),
            _ => return false,
        };
        if intruders.is_empty() {
            return false;
        }

        // Detach first, then re-home. The side home is looked up AFTER
        // detaching so it cannot be skewed by the intruders it is re-homing.
        if let Some(Tile::Container(container)) = self.tree.tiles.get_mut(group) {
            for id in &intruders {
                container.remove_child(*id);
            }
        }
        let target = self.side_home().or_else(|| self.tree.root());
        match target {
            Some(target) if target != group => {
                if let Some(Tile::Container(container)) = self.tree.tiles.get_mut(target) {
                    for id in &intruders {
                        container.add_child(*id);
                    }
                    return true;
                }
                self.put_back(group, &intruders);
                false
            }
            _ => {
                self.put_back(group, &intruders);
                false
            }
        }
    }

    /// Return detached panes to `group`. Losing a pane the user can no longer
    /// reach would be a worse outcome than the layout violation being fixed.
    fn put_back(&mut self, group: TileId, panes: &[TileId]) {
        if let Some(Tile::Container(container)) = self.tree.tiles.get_mut(group) {
            for id in panes {
                container.add_child(*id);
            }
        }
    }

    /// Where side panes belong: the container holding the MOST of them — the
    /// left tab strip in the default layout, or wherever the user has gathered
    /// them — preferring a `Tabs` when two containers tie. Never the document
    /// group (3D views own that one), so a pane re-homed here cannot land back
    /// among the model tabs.
    ///
    /// Identified by CONTENT rather than by shape, so it follows the user's
    /// arrangement instead of assuming the default one.
    fn side_home(&self) -> Option<TileId> {
        let group = self.document_group();
        // `Tiles::iter` walks a HashMap, so the ranking key has to break every
        // tie by itself or the answer wanders between runs: most side panes,
        // then a `Tabs` over a split, then the OLDEST tile (ids count up, so
        // reversing the id prefers the container that was there first).
        let mut best: Option<((usize, bool, std::cmp::Reverse<u64>), TileId)> = None;
        for (id, tile) in self.tree.tiles.iter() {
            let Tile::Container(container) = tile else {
                continue;
            };
            if Some(*id) == group {
                continue;
            }
            let side_panes = container
                .children()
                .filter(|child| {
                    matches!(
                        self.tree.tiles.get(**child),
                        Some(Tile::Pane(kind)) if !matches!(kind, PaneKind::Document(_))
                    )
                })
                .count();
            if side_panes == 0 {
                continue;
            }
            let rank = (
                side_panes,
                matches!(container, Container::Tabs(_)),
                std::cmp::Reverse(id.0),
            );
            if best.is_none_or(|(current, _)| rank > current) {
                best = Some((rank, *id));
            }
        }
        best.map(|(_, id)| id)
    }

    pub fn show_plugin_panel(&mut self, engine: &EngineState, id: &str) -> Result<(), String> {
        if !workbench::plugin_panels(engine, &engine.settings.workbench).iter().any(|p| p["id"] == id) {
            return Err("Panel is unavailable or not claimed by the active workbench".into());
        }
        self.sync_plugin_panes(engine);
        let index = self.plugin_ids.iter().position(|p| p == id).ok_or("Panel is unavailable")?;
        self.show_pane(PaneKind::Plugin(index as u64));
        Ok(())
    }

    fn sync_plugin_panes(&mut self, engine: &EngineState) {
        let catalogue = engine.plugin_catalogue();
        for panel in catalogue["panels"].as_array().into_iter().flatten() {
            let Some(id) = panel["id"].as_str() else { continue };
            let index = match self.plugin_ids.iter().position(|s| s == id) {
                Some(index) => index,
                None => { self.plugin_ids.push(id.to_owned()); self.dirty = true; self.plugin_ids.len() - 1 }
            };
            if self.find_pane(PaneKind::Plugin(index as u64)).is_none() {
                if let Some(home) = self.side_home() {
                    let tile = self.tree.tiles.insert_pane(PaneKind::Plugin(index as u64));
                    if let Some(Tile::Container(container)) = self.tree.tiles.get_mut(home) { container.add_child(tile); }
                    self.dirty = true;
                }
            }
        }
        let claimed = workbench::plugin_panels(engine, &engine.settings.workbench);
        let visibility: Vec<_> = self.tree.tiles.iter().filter_map(|(tile, pane)| {
            let Tile::Pane(PaneKind::Plugin(index)) = pane else { return None };
            let visible = self.plugin_ids.get(*index as usize).is_some_and(|id| claimed.iter().any(|p| p["id"].as_str() == Some(id)));
            Some((*tile, visible))
        }).collect();
        for (tile, visible) in visibility { self.tree.tiles.set_visible(tile, visible); }
    }

    /// Serialize the layout through the unified persistence seam (best-effort).
    /// The eCAD door's notes ([`Self::surface_ecad_pane`]) are written INTO the
    /// tree's object under [`ECAD_DECLINED_KEY`], not around it: `Tree`
    /// ignores a field it does not know, so a build from before the notes still
    /// reads this file as its layout, and this build still reads that build's.
    fn save(&self, store: &dyn ModelStore) {
        let Ok(mut json) = serde_json::to_value(&self.tree) else {
            return;
        };
        if let (Some(fields), Ok(notes)) = (json.as_object_mut(), serde_json::to_value(&self.ecad_declined)) {
            fields.insert(ECAD_DECLINED_KEY.into(), notes);
        }
        json["brepPluginIds"] = serde_json::json!(self.plugin_ids);
        json[INSTRUCTIONS_ARRANGED_KEY] = serde_json::json!(self.instructions_arranged);
        let _ = store.write(DOCK_LAYOUT_KEY, &json.to_string());
    }
}

/// The side column's floor, in points of WINDOW width: the default 30 % share
/// left 384 pt at 1280x800, where five or more pane titles elide ("Hist…",
/// "Qual…") and pane toolbars clip. 420 is the
/// 30 % of the 1400-wide window every test-mcp script runs in, so the gate's
/// layout does not move.
pub const SIDE_FLOOR: f32 = 420.0;
/// …but never more than this fraction of the window, so a small window keeps
/// most of its width for the viewport.
pub const SIDE_FLOOR_MAX_FRACTION: f32 = 0.40;

/// Raise the side column's share of a `[ side | documents ]` root split to
/// [`SIDE_FLOOR`] (capped at [`SIDE_FLOOR_MAX_FRACTION`] of `window_width`) when
/// it is narrower. A column at or above the floor — the default at 1400 wide and
/// up, or one the user dragged wider — is left exactly as it is; one dragged
/// narrower comes back to the floor. Layouts of another shape (a vertical root,
/// three columns) are not touched. Returns whether the shares changed.
fn apply_side_floor(tree: &mut Tree<PaneKind>, document_group: Option<TileId>, window_width: f32) -> bool {
    let (Some(root), Some(documents)) = (tree.root, document_group) else { return false };
    if window_width <= 0.0 {
        return false;
    }
    let Some(Tile::Container(Container::Linear(linear))) = tree.tiles.get_mut(root) else { return false };
    if linear.dir != egui_tiles::LinearDir::Horizontal || linear.children.len() != 2 || !linear.children.contains(&documents) {
        return false;
    }
    let side = if linear.children[0] == documents { linear.children[1] } else { linear.children[0] };
    let total = linear.shares[side] + linear.shares[documents];
    let floor = SIDE_FLOOR.min(SIDE_FLOOR_MAX_FRACTION * window_width) / window_width;
    if total <= 0.0 || linear.shares[side] / total >= floor - 1e-4 {
        return false;
    }
    linear.shares.set_share(side, floor * total);
    linear.shares.set_share(documents, (1.0 - floor) * total);
    true
}

/// The default layout: a horizontal split of `[ tabs(side panes) | viewport ]`.
///
/// Every side pane is a TAB in one full-height strip down the left, so a fresh
/// install opens on one titled pane using the whole height rather than seven
/// slivers stacked in a column. Splitting them apart is a drag away; gathering
/// them back is not obvious, which is why the tabbed arrangement is the default
/// and not the other way round.
fn default_tree() -> Tree<PaneKind> {
    let mut tiles = Tiles::default();
    let side: Vec<TileId> = PaneKind::SIDE
        .into_iter()
        .map(|k| tiles.insert_pane(k))
        .collect();
    let side_container = tiles.insert_tab_tile(side);
    // A placeholder document: ids are process-unique, so the real one is put in
    // by `sync_document_panes` on the first frame. It lives in a `Tabs`
    // container from the start — that container IS the document tab bar.
    let placeholder = tiles.insert_pane(PaneKind::Document(0));
    let viewport = tiles.insert_tab_tile(vec![placeholder]);
    let root = tiles.insert_horizontal_tile(vec![side_container, viewport]);
    // Bias the root split so the side column starts narrow (relative shares).
    if let Some(Tile::Container(Container::Linear(linear))) = tiles.get_mut(root) {
        linear.shares.set_share(side_container, 0.30);
        linear.shares.set_share(viewport, 0.70);
    }
    Tree::new("brep-dock", root, tiles)
}

/// The side panes that existed on 2026-09-10, when a workbench
/// stopped DELETING the panes it did not claim and began hiding them. Every
/// layout written since holds all of these; a layout from the scheme before it
/// lacks the ones its workbench did not claim.
const PANES_WHEN_HIDING_BEGAN: [PaneKind; 7] = [
    PaneKind::History,
    PaneKind::Scene,
    PaneKind::Expressions,
    PaneKind::AssemblyConstraints,
    PaneKind::Bom,
    PaneKind::WireHarness,
    PaneKind::Pmi,
];

/// A deserialized tree made to describe the CURRENT pane set, or `None` when it
/// cannot be, in which case the caller uses [`default_tree`].
///
/// It needs a root and at least one document pane: a layout with no document
/// pane has nowhere to put the 3D views and no record of where the group
/// belonged. (The document COUNT is not checked: a saved layout legitimately
/// holds as many as were open, and `sync_document_panes` renumbers them onto
/// this session's documents.)
///
/// A side pane the file lacks decides the rest, and there are two reasons a
/// file can lack one:
///
/// * **It was written before the pane existed.** Side tabs don't close, an
///   evicted pane is re-homed, and neither simplify nor GC drops a hidden tile,
///   so a layout written by the current scheme lacks exactly the panes added
///   since it was written. It holds the user's arrangement of everything else,
///   so it is KEPT, and each missing pane is added as a tab to the side panes'
///   home ([`DockState::side_home`]), where the default layout keeps it too.
///   Discarding it instead replaced a customised layout with the default the
///   first time a new pane shipped — and wrote the default back over the file
///   on the first frame, so the arrangement was gone for good. Measured with
///   the Sheets pane: a side column narrowed to 0.2 with Scene torn out into
///   its own tile came back at 0.3 with Scene re-tabbed.
/// * **It was written by the scheme before hiding** (the workbench deleted the
///   panes it did not claim), recognisable by a missing pane from
///   [`PANES_WHEN_HIDING_BEGAN`]. Such a file holds no opinion about where its
///   missing panes belong, and guessing one produces a layout nobody chose, so
///   it is DISCARDED for the documented default.
fn salvage(tree: Tree<PaneKind>) -> Option<Tree<PaneKind>> {
    tree.root()?;
    let mut documents = false;
    let mut side = std::collections::HashSet::new();
    for tile in tree.tiles.tiles() {
        match tile {
            Tile::Pane(PaneKind::Document(_)) => documents = true,
            Tile::Pane(kind) => {
                side.insert(*kind);
            }
            Tile::Container(_) => {}
        }
    }
    if !documents || PANES_WHEN_HIDING_BEGAN.iter().any(|kind| !side.contains(kind)) {
        return None;
    }
    let missing: Vec<PaneKind> = PaneKind::SIDE
        .into_iter()
        .filter(|kind| !side.contains(kind))
        .collect();
    if missing.is_empty() {
        return Some(tree);
    }
    let mut dock = DockState { tree, plugin_ids: Vec::new(), dirty: false, snapshot: Vec::new(), dialogs: None, ports: None, ecad_entry: None, ecad_declined: Vec::new(), instructions_arranged: false, mobile: CompactDock::default() };
    let home = dock.side_home()?;
    for kind in missing {
        let pane = dock.tree.tiles.insert_pane(kind);
        match dock.tree.tiles.get_mut(home) {
            Some(Tile::Container(container)) => container.add_child(pane),
            _ => return None,
        }
    }
    Some(dock.tree)
}

/// The per-frame `egui_tiles::Behavior`: draws each pane by delegating to the
/// owning panel's existing `show(...)`, and collects the cross-panel requests +
/// a layout-edit flag for the shell to act on after `Tree::ui`.
struct DockBehavior<'a> {
    touch: bool,
    docs: &'a mut Documents,
    plugins: &'a mut crate::plugins::PluginsPanel,
    plugin_ids: Vec<String>,
    viewport: &'a mut Viewport,
    history: &'a mut HistoryPanel,
    bom: &'a mut BomPanel,
    assembly_constraints: &'a mut AssemblyConstraintsPanel,
    wire_harness: &'a mut WireHarnessPanel,
    pmi: &'a mut PmiPanel,
    sheets: &'a mut SheetsPanel,
    scene: &'a mut ScenePanel,
    expressions: &'a mut ExpressionsPanel,
    qualify: &'a mut QualifyPanel,
    family_table: &'a mut FamilyTableEditor,
    update_components: &'a mut UpdateComponents,
    model_store: &'a dyn ModelStore,
    plm: &'a mut crate::panels::plm_host::PlmHost,
    cam: &'a mut CamPanel,
    instructions: &'a mut crate::panels::instructions::InstructionsPanel,
    instructions_player: &'a mut crate::panels::instructions_player::InstructionsPlayerPanel,
    simulation: &'a mut crate::panels::simulation::SimulationPanel,
    // --- outputs, drained after Tree::ui -----------------------------------
    insert_component_requested: bool,
    feature_focus: Option<String>,
    component_request: Option<ComponentActionRequest>,
    save_file: Option<super::file::SaveRequest>,
    document_tabs: TabsOutcome,
    /// The tab bar's own title spacing, captured at construction from the live
    /// visuals. `on_tab_button` gets no `Ui`, and it needs this to reproduce
    /// egui_tiles' close-button geometry for the verifier's hit rect.
    tab_title_spacing: f32,
    /// This frame's ELIDED side-pane titles, by tab tile: the shortened galley
    /// the tab draws and the full title its tooltip shows. Filled per tab bar
    /// by [`fit_tab_titles`] before that bar's tabs draw; a tab absent here
    /// draws its whole title.
    tab_fit: std::collections::HashMap<TileId, (std::sync::Arc<egui::Galley>, String)>,
    layout_changed: bool,
    /// Panes whose `pane_ui` ran this frame (drawn = visible AND, if tabbed, the
    /// active tab) — feeds the `__brepDock` snapshot.
    rendered: Vec<PaneKind>,
}

/// Whether `tile_id` is a DOCUMENT tab. That single predicate is the whole rule
/// for the document group: such a tab closes (its `✕` shuts the model) and
/// cannot be dragged (tearing it out would put a 3D view outside the group).
fn is_document_tile(tiles: &Tiles<PaneKind>, tile_id: TileId) -> bool {
    matches!(tiles.get(tile_id), Some(Tile::Pane(PaneKind::Document(_))))
}

impl<'a> DockBehavior<'a> {
    fn new(ctx: DockContext<'a>) -> Self {
        DockBehavior {
            touch: false,
            docs: ctx.docs,
            plugins: ctx.plugins,
            plugin_ids: Vec::new(),
            viewport: ctx.viewport,
            history: ctx.history,
            bom: ctx.bom,
            assembly_constraints: ctx.assembly_constraints,
            wire_harness: ctx.wire_harness,
            pmi: ctx.pmi,
            sheets: ctx.sheets,
            scene: ctx.scene,
            expressions: ctx.expressions,
            qualify: ctx.qualify,
            family_table: ctx.family_table,
            update_components: ctx.update_components,
            model_store: ctx.model_store,
            plm: ctx.plm,
            cam: ctx.cam,
            instructions: ctx.instructions,
            instructions_player: ctx.instructions_player,
            simulation: ctx.simulation,
            insert_component_requested: false,
            feature_focus: None,
            component_request: None,
            save_file: None,
            document_tabs: TabsOutcome::default(),
            tab_title_spacing: 0.0,
            tab_fit: std::collections::HashMap::new(),
            layout_changed: false,
            rendered: Vec::new(),
        }
    }

    /// Clear the hit rects of every side pane not in `rendered`. The match is
    /// exhaustive on purpose: a new pane that publishes rects must say here
    /// whether it has any to retract.
    fn retract_undrawn(&mut self, rendered: &[PaneKind]) {
        for kind in PaneKind::SIDE {
            if rendered.contains(&kind) {
                continue;
            }
            match kind {
                PaneKind::History => self.history.clear_hits(),
                PaneKind::Bom => self.bom.clear_hits(),
                PaneKind::AssemblyConstraints => self.assembly_constraints.clear_hits(),
                PaneKind::WireHarness => self.wire_harness.clear_hits(),
                PaneKind::Pmi => self.pmi.clear_hits(),
                PaneKind::Sheets => self.sheets.clear_hits(),
                PaneKind::Scene => self.scene.clear_hits(),
                PaneKind::Expressions => self.expressions.clear_hits(),
                PaneKind::Qualify => self.qualify.clear_hits(),
                PaneKind::FamilyTable => self.family_table.clear_hits(),
                PaneKind::Cam => self.cam.clear_hits(),
                PaneKind::Instructions => self.instructions.clear_hits(),
                PaneKind::InstructionsPlayer => self.instructions_player.clear_hits(),
                PaneKind::Simulation => self.simulation.clear_hits(),
                PaneKind::Plm | PaneKind::Plugin(_) => {}
                // The eCAD parts pane's rects (`parts:`) are cleared every frame
                // by `ecad_parts::take_add_part_request`, so an undrawn one
                // already publishes none; the inspector publishes none, and the
                // editor's (`ecad/`) belong to the document pane.
                PaneKind::EcadLibrary | PaneKind::EcadInspector | PaneKind::Document(_) => {}
            }
        }
    }
}

impl<'a> Behavior<PaneKind> for DockBehavior<'a> {
    fn tab_bar_height(&self, _style: &egui::Style) -> f32 { if self.touch { 44.0 } else { 24.0 } }
    /// The refreshed tab look (ui-refresh-spec section 5, Tabs), drawn over
    /// egui_tiles' own geometry: the tab is exactly as wide as the default
    /// renderer makes it (the title in the Button style, `tab_title_spacing`
    /// either side, the close square), so `fit_tab_titles` and the `✕` rect
    /// `on_tab_button` derives stay true. Inactive tabs are `text.secondary`
    /// with a hover overlay; the active tab is `text.primary` over a 2 px
    /// accent underline, and a document tab also sits on a raised fill with
    /// rounded top corners. `on_tab_button` is called exactly as the default
    /// renderer calls it.
    fn tab_ui(
        &mut self,
        tiles: &mut Tiles<PaneKind>,
        ui: &mut egui::Ui,
        id: egui::Id,
        tile_id: TileId,
        state: &TabState,
    ) -> egui::Response {
        let theme = crate::theme::Theme::of(ui);
        let c = &theme.colors;
        let text = self.tab_title_for_tile(tiles, tile_id);
        let close_size = egui::Vec2::splat(self.close_button_outer_size());
        let close_left_padding = 4.0;
        let font = egui::TextStyle::Button.resolve(ui.style());
        let galley = text.into_galley(ui, Some(egui::TextWrapMode::Extend), f32::INFINITY, font);
        let x_margin = self.tab_title_spacing;
        let width = galley.size().x + 2.0 * x_margin + f32::from(state.closable) * (close_left_padding + close_size.x);
        let (_, tab_rect) = ui.allocate_space(egui::vec2(width, ui.available_height()));
        let draggable = self.is_tile_draggable(tiles, tile_id);
        let sense = if draggable { egui::Sense::click_and_drag() } else { egui::Sense::click() };
        let tab_response = ui.interact(tab_rect, id, sense);
        let tab_response = if draggable { tab_response.on_hover_cursor(egui::CursorIcon::Grab) } else { tab_response };
        if ui.is_rect_visible(tab_rect) && !state.is_being_dragged {
            let document = is_document_tile(tiles, tile_id);
            let r = crate::theme::radius::BUTTON as u8;
            let top = egui::CornerRadius { nw: r, ne: r, sw: 0, se: 0 };
            let body = tab_rect.shrink2(egui::vec2(0.5, 0.0));
            if state.active && document {
                ui.painter().rect(body.with_min_y(body.top() + 2.0), top, c.bg_raised, egui::Stroke::new(crate::theme::BORDER, c.border_subtle), egui::StrokeKind::Inside);
            } else if tab_response.hovered() {
                ui.painter().rect_filled(body.shrink2(egui::vec2(0.0, 2.0)), crate::theme::radius::INPUT, c.hover);
            }
            if state.active {
                let bar = egui::Rect::from_min_max(
                    egui::pos2(tab_rect.left() + 4.0, tab_rect.bottom() - crate::theme::RING),
                    egui::pos2(tab_rect.right() - 4.0, tab_rect.bottom()),
                );
                ui.painter().rect_filled(bar, 1.0, c.accent_ring);
            }
            if tab_response.has_focus() {
                crate::ui_kit::paint::focus_ring(ui, tab_rect.shrink(2.0), crate::theme::radius::BUTTON, &theme);
            }
            let ink = if state.active { c.text_primary } else { c.text_secondary };
            let at = egui::Align2::LEFT_CENTER.align_size_within_rect(galley.size(), tab_rect.shrink(x_margin)).min;
            ui.painter().galley(at, galley, ink);
            if state.closable {
                let close_rect = egui::Align2::RIGHT_CENTER.align_size_within_rect(close_size, tab_rect.shrink(x_margin));
                let close_id = ui.auto_id_with("tab_close_btn");
                let close = ui.interact(close_rect, close_id, egui::Sense::click_and_drag()).on_hover_cursor(egui::CursorIcon::Default);
                let mark = close_rect.shrink(self.close_button_inner_margin());
                if close.hovered() {
                    ui.painter().rect_filled(close_rect.expand(2.0), crate::theme::radius::INPUT, c.pressed);
                }
                let ink = if close.hovered() || state.active { c.text_primary } else { c.text_secondary };
                crate::ui_kit::paint::cross(ui.painter(), mark.center(), mark.width().min(mark.height()) / 2.0, egui::Stroke::new(1.4, ink));
                if close.clicked() || tab_response.clicked_by(egui::PointerButton::Middle) {
                    if self.on_tab_close(tiles, tile_id) {
                        tiles.remove(tile_id);
                    }
                }
            }
        }
        self.on_tab_button(tiles, tile_id, tab_response)
    }
    fn close_button_outer_size(&self) -> f32 { if self.touch { 44.0 } else { 12.0 } }
    fn close_button_inner_margin(&self) -> f32 { if self.touch { 16.0 } else { 2.0 } }
    fn pane_ui(
        &mut self,
        ui: &mut egui::Ui,
        _tile_id: TileId,
        pane: &mut PaneKind,
    ) -> UiResponse {
        self.rendered.push(*pane);
        // Paint the side-pane background with the SAME fill the old
        // `Panel::left("brep-controls")` used (`visuals().panel_fill`), so the
        // docked panels read exactly like the previous side panel — not the
        // egui_tiles default (which leaves the pane transparent over the darker
        // central fill). The viewport paints its own 3D, so skip it.
        if !matches!(*pane, PaneKind::Document(_)) {
            let visuals = ui.visuals();
            ui.painter()
                .rect_filled(ui.max_rect(), 0.0, visuals.panel_fill);
        }
        match *pane {
            // Only the ACTIVE document's pane is ever drawn — egui_tiles shows
            // one tab at a time, and the tab bar was pointed at the active
            // document by `sync_document_panes` before this ran. The 3D body
            // keeps its own click/drag (camera orbit + picking), so we NEVER
            // report a pane drag here.
            PaneKind::Document(_) => {
                // An eCAD workbench draws its editor here instead of the 3D
                // view; the editor lives on the document, beside its engine.
                let doc = self.docs.view_mut();
                match workbench::ecad::Target::of_workbench(&doc.engine.settings.workbench) {
                    Some(target) => self.viewport.show_ecad(ui, doc, target),
                    None => self.viewport.show(ui, &mut doc.engine),
                }
            }
            PaneKind::EcadLibrary => {
                let doc = self.docs.view_mut();
                match workbench::ecad::Target::of_workbench(&doc.engine.settings.workbench) {
                    Some(workbench::ecad::Target::Pcb) => doc.ecad.pcb.library_panel(ui),
                    // Claimed by Diagram and PCB only, so never drawn elsewhere.
                    _ => {}
                }
            }
            PaneKind::EcadInspector => {
                let doc = self.docs.view_mut();
                match workbench::ecad::Target::of_workbench(&doc.engine.settings.workbench) {
                    Some(workbench::ecad::Target::Pcb) => doc.ecad.pcb.inspector(ui),
                    Some(workbench::ecad::Target::Symbol) => doc.ecad.symbol.properties(ui),
                    Some(workbench::ecad::Target::Pads) => doc.ecad.pads.properties(ui),
                    None => {}
                }
            }
            PaneKind::History => scroll(ui, "dock-history", |ui| {
                self.history.show(ui, self.docs.engine_mut());
                // The ACOMP palette pick opens the COMPONENT SELECTOR, not a bare
                // feature dialog — bubbled to the shell (the file dialog is shell-owned).
                self.insert_component_requested |= self.history.take_insert_component_request();
            }),
            PaneKind::Bom => {
                // VERTICAL only, even though a BOM is as wide as its configured
                // columns: the column tree owns its own HORIZONTAL scrolling,
                // because a scroll area out here would carry the frozen columns
                // away with everything else. (The shared `scroll` helper is
                // vertical-only too, but the BOM wants `auto_shrink` off.)
                egui::ScrollArea::vertical()
                    .id_salt("dock-bom")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let document = self.docs.active().name().map(str::to_string);
                        let document_id = self.docs.active().id();
                        // While a Work part is edited in place the BOM is still
                        // the ASSEMBLY's product structure, with the work line
                        // marked; double click another line to switch to it.
                        let in_place = self.docs.work_part_in_place();
                        self.bom.set_work_part(
                            in_place.then(|| self.docs.work_part_path().map(str::to_string)).flatten(),
                        );
                        let engine = if in_place { self.docs.tab_engine_mut() } else { self.docs.engine_mut() };
                        let outcome = self.bom.show(
                            ui,
                            engine,
                            self.model_store,
                            self.update_components,
                            document.as_deref(),
                            document_id,
                        );
                        if outcome.focus.is_some() {
                            // The BOM's Edit action: roll to the owning feature
                            // and open it in the history panel.
                            self.feature_focus = outcome.focus;
                        }
                        if outcome.component.is_some() {
                            self.component_request = outcome.component;
                        }
                        if outcome.save_file.is_some() {
                            self.save_file = outcome.save_file;
                        }
                        if let Some((key, value)) = outcome.work_part_attribute {
                            if let Err(error) = self.docs.engine_mut().set_document_part_attribute(&key, value) {
                                self.docs.engine_mut().push_notice(format!("BOM: {error}"));
                            }
                        }
                        if outcome.update_components {
                            if let Err(error) = self.update_components.run(self.docs.engine_mut(), self.model_store) {
                                self.docs.engine_mut().push_notice(format!("Update components: {error}"));
                            }
                        }
                    });
            }
            PaneKind::AssemblyConstraints => scroll(ui, "dock-constraints", |ui| {
                self.assembly_constraints.show(
                    ui,
                    self.docs.engine_mut(),
                    self.model_store,
                    self.update_components,
                );
            }),
            PaneKind::WireHarness => {
                // Vertical only, like the BOM: the column tree owns its own
                // horizontal scrolling (a frozen column must not scroll away).
                egui::ScrollArea::vertical()
                    .id_salt("dock-wire-harness")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.wire_harness.show(ui, self.docs.engine_mut());
                    });
            }
            PaneKind::Pmi => scroll(ui, "dock-pmi", |ui| {
                self.pmi.show(ui, self.docs.engine_mut());
            }),
            PaneKind::Sheets => {
                // Vertical only, like the BOM and the harness: the column tree
                // owns its own horizontal scrolling.
                egui::ScrollArea::vertical()
                    .id_salt("dock-sheets")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        self.sheets.show(ui, self.docs.engine_mut());
                    });
            }
            PaneKind::Scene => scroll(ui, "dock-scene", |ui| {
                self.scene.show(ui, self.docs.engine_mut());
            }),
            // The panel has no ScrollArea of its own: a long variable sheet or
            // variable list overflowed the pane with no way to reach the rest.
            PaneKind::Expressions => scroll(ui, "dock-expressions", |ui| {
                self.expressions.show(ui, self.docs.engine_mut());
            }),
            // ONE panel on THREE surfaces: it draws the same connection points
            // whatever the central tile shows, and only its jump buttons care
            // which that is — so, unlike the eCAD panes, the target is passed
            // IN rather than dispatched on.
            PaneKind::Qualify => scroll(ui, "dock-qualify", |ui| {
                let doc = self.docs.view_mut();
                let target = workbench::ecad::Target::of_workbench(&doc.engine.settings.workbench);
                self.qualify.show(ui, &mut doc.engine, &mut doc.ecad, target);
            }),
            // The table scrolls itself (both ways, a wide family is wide), so
            // no outer wrap. Generate writes beside the family's own file.
            PaneKind::FamilyTable => {
                let doc = self.docs.active_mut();
                let identity = doc.name().map(str::to_string);
                let dirty = doc.dirty_marker();
                self.family_table.show(ui, &mut doc.engine, self.model_store, identity.as_deref(), dirty);
                // Save and generate (a PLM family with unsaved edits): save it
                // here, where the document is; Generate starts once it landed.
                if self.family_table.take_save_request() {
                    let document = doc.engine.history_request_json();
                    if let Some(name) = identity.as_deref() {
                        crate::plm::thumbnail::stage_save(self.model_store, name, &document, &doc.engine, doc.id());
                    }
                    match identity.as_deref().map(|name| self.model_store.write(name, &document)) {
                        Some(Ok(())) => doc.mark_clean(),
                        Some(Err(error)) => self.family_table.save_failed(error),
                        None => self.family_table.save_failed("the family has never been saved".into()),
                    }
                }
            }
            PaneKind::Plugin(index) => {
                if let Some(id) = self.plugin_ids.get(index as usize) {
                    self.plugins.show_panel(ui, self.docs.engine_mut(), id);
                }
            }
            PaneKind::Plm => scroll(ui, "dock-plm", |ui| self.plm.ui(ui, self.docs)),
            PaneKind::Cam => scroll(ui, "dock-cam", |ui| {
                self.cam.show(ui, self.docs.engine_mut(), self.model_store);
            }),
            PaneKind::Instructions => scroll(ui, "dock-instructions", |ui| {
                self.instructions.show(ui, self.docs.engine_mut());
            }),
            PaneKind::InstructionsPlayer => scroll(ui, "dock-instructions-player", |ui| {
                let client = self.model_store.plm_client();
                self.instructions_player.show(ui, self.docs.engine_mut(), client.as_ref());
            }),
            PaneKind::Simulation => scroll(ui, "dock-simulation", |ui| {
                self.simulation.show(ui, self.docs.engine_mut());
            }),
        }
        UiResponse::None
    }

    /// A document tab is titled by its FILE, with a bullet while it has unsaved
    /// changes — the tab bar is the only place that state is visible now that
    /// several models are open at once. Every other pane keeps its fixed title.
    fn tab_title_for_pane(&mut self, pane: &PaneKind) -> egui::WidgetText {
        match pane {
            PaneKind::Plugin(index) => self.plugin_ids.get(*index as usize).map(|id| {
                self.docs.engine().plugin_catalogue()["panels"].as_array().into_iter().flatten()
                    .find(|p| p["id"].as_str() == Some(id)).and_then(|p| p["label"].as_str()).unwrap_or(id).to_owned()
            }).unwrap_or_else(|| "Unavailable plugin".into()).into(),
            PaneKind::Document(id) => match self.docs.iter().find(|d| d.id() == *id) {
                Some(doc) => {
                    crate::panels::document_tabs::display_title(doc).into()
                }
                // A pane whose document is gone is about to be removed by
                // `sync_document_panes`; it must not panic in the meantime.
                None => pane.title().into(),
            },
            _ => pane.title().into(),
        }
    }

    /// A tab ELIDED to fit its bar draws the shortened galley
    /// ([`Behavior::top_bar_right_ui`] decided it); every other tab its title.
    fn tab_title_for_tile(&mut self, tiles: &Tiles<PaneKind>, tile_id: TileId) -> egui::WidgetText {
        if let Some((galley, _)) = self.tab_fit.get(&tile_id) {
            return egui::WidgetText::Galley(galley.clone());
        }
        match tiles.get(tile_id) {
            Some(Tile::Pane(pane)) => self.tab_title_for_pane(pane),
            Some(Tile::Container(container)) => format!("{:?}", container.kind()).into(),
            None => "MISSING TILE".into(),
        }
    }

    /// Called for each tab bar BEFORE its tabs draw, with the bar's whole
    /// width available — the one moment the width and the titles are both in
    /// hand, so this is where a crowded bar's titles are fitted to it.
    fn top_bar_right_ui(
        &mut self,
        tiles: &Tiles<PaneKind>,
        ui: &mut egui::Ui,
        _tile_id: TileId,
        tabs: &egui_tiles::Tabs,
        _scroll_offset: &mut f32,
    ) {
        let spacing = self.tab_title_spacing;
        let titles: Vec<(TileId, String, bool)> = tabs
            .children
            .iter()
            .filter(|id| tiles.is_visible(**id))
            .filter_map(|id| match tiles.get(*id) {
                Some(Tile::Pane(pane)) => {
                    let text = self.tab_title_for_pane(pane).text().to_string();
                    Some((*id, text, is_document_tile(tiles, *id)))
                }
                _ => None,
            })
            .collect();
        for (id, full, galley) in fit_tab_titles(ui, &titles, ui.available_width(), spacing, self.close_button_outer_size()) {
            self.tab_fit.insert(id, (galley, full));
        }
    }

    /// Only a DOCUMENT tab closes — that is the model's `✕`. Side panels have no
    /// re-open affordance, so they are shown/hidden by workbench and rearranged
    /// by drag, never destroyed.
    fn is_tab_closable(&self, tiles: &Tiles<PaneKind>, tile_id: TileId) -> bool {
        is_document_tile(tiles, tile_id)
    }

    /// A `✕` click. We REFUSE the removal (`false`) and hand the request to the
    /// shell instead: closing a model has to run the unsaved-changes prompt and
    /// drop the document, and only then does its pane go — removed by
    /// `sync_document_panes`. Letting egui_tiles delete the tile here would
    /// close the tab while leaving the document open.
    fn on_tab_close(&mut self, tiles: &mut Tiles<PaneKind>, tile_id: TileId) -> bool {
        if let Some(Tile::Pane(PaneKind::Document(id))) = tiles.get(tile_id) {
            if let Some(index) = self.docs.iter().position(|d| d.id() == *id) {
                self.document_tabs.close = Some(index);
            }
        }
        false
    }

    /// Publish each document tab's screen rect for the headed verifier, keyed
    /// `doctab:<index>` exactly as the old hand-drawn strip did, so the existing
    /// browser checks drive the real tab bar unchanged. This is the hook the
    /// default tab renderer offers for precisely this — it hands back the tab
    /// button's own `Response`, so we keep egui_tiles' native tab drawing.
    fn on_tab_button(
        &mut self,
        tiles: &mut Tiles<PaneKind>,
        tile_id: TileId,
        button_response: egui::Response,
    ) -> egui::Response {
        if let Some(Tile::Pane(PaneKind::Document(id))) = tiles.get(tile_id) {
            if let Some(index) = self.docs.iter().position(|d| d.id() == *id) {
                let tab = button_response.rect;
                // The `✕` is not routed through this hook (egui_tiles calls it
                // once per tab, with the whole tab), so its rect is DERIVED the
                // same way the default tab renderer lays it out: a
                // `close_button_outer_size` square, right-centered in the tab
                // inset by the title spacing. Both inputs come from this same
                // `Behavior`, so an override moves the published rect with it.
                let close = egui::Align2::RIGHT_CENTER.align_size_within_rect(
                    egui::Vec2::splat(self.close_button_outer_size()),
                    tab.shrink(self.tab_title_spacing),
                );
                self.document_tabs.hits.push((format!("doctab:{index}"), tab));
                self.document_tabs
                    .hits
                    .push((format!("doctab:{index}:close"), close));
            }
        }
        // A side pane's tab, keyed by its title (`pane:assembly-parts`), so a
        // script can see whether a crowded strip still shows it whole.
        if let Some(Tile::Pane(pane)) = tiles.get(tile_id) {
            if !matches!(pane, PaneKind::Document(_)) {
                let key = format!("pane:{}", pane.title().to_lowercase().replace(' ', "-"));
                self.document_tabs.hits.push((key, button_response.rect));
            }
        }
        match self.tab_fit.get(&tile_id) {
            Some((_, full)) => button_response.on_hover_text(full.as_str()),
            None => button_response,
        }
    }

    /// A document tab can't be picked up: dragging one out would tear a 3D view
    /// into its own container somewhere else in the tree, which is the mirror
    /// image of the violation `evict_foreign_panes_from_document_group` guards —
    /// the group must be the ONLY home for 3D views, as well as holding nothing
    /// but them. Side panes drag freely to re-dock.
    fn is_tile_draggable(&self, tiles: &Tiles<PaneKind>, tile_id: TileId) -> bool {
        !is_document_tile(tiles, tile_id)
    }

    fn on_edit(&mut self, _edit_action: EditAction) {
        self.layout_changed = true;
    }

    /// Every pane gets its own tab bar — that tab is the label AND the drag
    /// handle, so a default vertical stack still reads as titled, re-dockable
    /// panes (egui_tiles gives bare linear panes neither). Other simplifications
    /// stay at their defaults so the tree tidies itself after a drag / a
    /// workbench-membership removal.
    fn simplification_options(&self) -> egui_tiles::SimplificationOptions {
        egui_tiles::SimplificationOptions {
            all_panes_must_have_tabs: true,
            ..Default::default()
        }
    }

    /// Match the tab strip to the old side panel's fill (`panel_fill`) so a docked
    /// panel reads as one continuous surface (tab bar + body) in the SAME colour
    /// the previous `Panel::left` used — not the egui_tiles default strip colour.
    fn tab_bar_color(&self, visuals: &egui::Visuals) -> egui::Color32 {
        visuals.panel_fill
    }

    /// Give EVERY tab a visible chip so it reads as a tab — egui_tiles' default
    /// leaves inactive tabs fully transparent (they vanish into the strip). Reuse
    /// egui's standard widget fills: the active tab uses the "active" fill (it
    /// stands out as selected), inactive tabs the "inactive" resting fill (a muted
    /// but clearly-there chip). No hand-picked colours — same DRY rule as the rest.
    fn tab_bg_color(
        &self,
        visuals: &egui::Visuals,
        _tiles: &Tiles<PaneKind>,
        _tile_id: TileId,
        state: &TabState,
    ) -> egui::Color32 {
        if state.active {
            visuals.widgets.active.bg_fill
        } else {
            visuals.widgets.inactive.bg_fill
        }
    }
}

/// The narrowest a side-pane title is elided to, in points: about four
/// characters and the ellipsis, so an elided tab still says which pane it is.
/// A bar too narrow even for that scrolls, as it always did.
const MIN_TAB_TITLE: f32 = 40.0;

/// Fit a tab bar's titles to `width`. When every title fits whole, nothing
/// changes. Otherwise the LONGEST side-pane titles are elided (`…`) to one
/// shared cap, the widest that makes the bar fit — so short titles stay whole
/// and a crowded bar gives up characters from its longest names first, never
/// clipping the last tab mid-word behind a scroll arrow (the PCB dock's five
/// tabs at 420 pt read `Insp`, round five's audit, item 15). Document tabs
/// (their `✕`, their file names) are left alone. Returns each elided tab's
/// id, full title and the galley to draw.
fn fit_tab_titles(
    ui: &egui::Ui,
    titles: &[(TileId, String, bool)],
    width: f32,
    spacing: f32,
    close: f32,
) -> Vec<(TileId, String, std::sync::Arc<egui::Galley>)> {
    let natural = |text: &str| {
        egui::WidgetText::from(text)
            .into_galley(ui, Some(egui::TextWrapMode::Extend), f32::INFINITY, egui::TextStyle::Button)
            .size()
            .x
    };
    // What the bar spends besides the elidable titles: every tab's padding,
    // and the whole of each document tab.
    let mut fixed = 0.0;
    let mut elidable: Vec<(TileId, &str, f32)> = Vec::new();
    for (id, text, document) in titles {
        fixed += 2.0 * spacing;
        let w = natural(text);
        if *document {
            fixed += w + 4.0 + close;
        } else {
            elidable.push((*id, text, w));
        }
    }
    let budget = width - fixed - 2.0;
    let Some(cap) = shared_cap(&elidable.iter().map(|e| e.2).collect::<Vec<_>>(), budget) else {
        return Vec::new();
    };
    let cap = cap.max(MIN_TAB_TITLE);
    elidable
        .into_iter()
        .filter(|(_, _, w)| *w > cap + 0.5)
        .map(|(id, text, _)| {
            let galley = egui::WidgetText::from(text).into_galley(
                ui,
                Some(egui::TextWrapMode::Truncate),
                cap,
                egui::TextStyle::Button,
            );
            (id, text.to_string(), galley)
        })
        .collect()
}

/// The largest `cap` with `Σ min(width, cap) ≤ budget` — water-filling — or
/// `None` when the widths already fit whole.
fn shared_cap(widths: &[f32], budget: f32) -> Option<f32> {
    if widths.iter().sum::<f32>() <= budget {
        return None;
    }
    let mut sorted = widths.to_vec();
    sorted.sort_by(f32::total_cmp);
    let mut spent = 0.0;
    for (i, w) in sorted.iter().enumerate() {
        let left = sorted.len() - i;
        let cap = (budget - spent) / left as f32;
        if cap < *w {
            return Some(cap.max(0.0));
        }
        spent += w;
    }
    None
}

/// Wrap a pane body in its own vertical scroll area (unique id per pane so egui
/// never conflates their scroll state). Panels that self-scroll skip this.
fn scroll(ui: &mut egui::Ui, salt: &str, add: impl FnOnce(&mut egui::Ui)) {
    egui::ScrollArea::vertical()
        .id_salt(salt)
        .auto_shrink([false, false])
        .show(ui, add);
}

