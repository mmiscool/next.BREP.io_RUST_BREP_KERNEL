//! The Wire Harness panel — the connection list on the shared
//! [`crate::column_tree`] widget (its second consumer, as the widget's own
//! doc anticipated).
//!
//! One row per connection in the document's `wireHarness` block: its name,
//! its two endpoint PORTs (a dropdown of every termination port, shown by the
//! port's `portName` and stored by its feature id), its wire diameter, and —
//! from the last run's routing report — its routed length and status. Rows
//! are edited in place; every edit is a checkpointed document edit that
//! re-runs the history, whose tail re-routes (there is no Route button: the
//! model IS the router). Hovering a row highlights the two ports and the
//! bundle solids the wire runs through.
//!
//! The header carries **Add wire**, the **Build bundles** toggle (keep the
//! routing, skip the bundle solids) and the summary
//! `N connections | M endpoints | K routed`; below it the report's segment
//! problems (a spline attached at one end only) are listed so an unroutable
//! network explains itself.
//!
//! **Fixed length.** A wire's ⋯ menu (or a double click on its row) opens the
//! standard form for its length: a **Length** dropdown (Free / Fixed), the
//! **Set length** and **Min bend radius** expression fields, and the reported
//! length, set length and slack under the title. The tree shows the set length
//! and the slack in their own columns. A held wire's route sags to meet the
//! set length (`wire_harness_length.rs`); a wire too short for its ends says so
//! in its status, with the shortfall.
//!
//! Everything the panel knows comes from the engine
//! ([`EngineState::wire_harness_state`] / [`EngineState::wire_harness_report`]);
//! this struct holds only the widget's transient state.

use crate::automation::hit_keys::HitKeyDoc;
use crate::column_tree::{self, CellKind, ColumnLayout, ColumnSpec, ColumnTreeSpec, RowAction, RowNode};
use brep_render::engine_state::{ConnectionPatch, EngineState};
use brep_render::brep_kernel::{BundleStatus, PortKind, RouteResult, RouteStatus, WireHarnessConnection, WireHarnessReport};
use brep_render::style::{FieldKind, FormField};
use eframe::egui;
use serde_json::Value;
use std::collections::HashMap;

const NAME: &str = "name";
const FROM: &str = "from";
const TO: &str = "to";
const DIAMETER: &str = "diameter";
const LENGTH: &str = "length";
const STATUS: &str = "status";
const ACTIONS: &str = "actions";
const REMOVE: &str = "remove";
const EDIT_LENGTH: &str = "edit-length";

/// The length form's mode dropdown values.
const MODE_FREE: &str = "free";
const MODE_FIXED: &str = "fixed";

/// Status colours: routed green, an authoring problem amber, a hard problem red.
const ROUTED_COLOR: &str = "#3fb950";
const WARN_COLOR: &str = "#d29922";
const ERROR_COLOR: &str = "#f85149";

/// The panel's transient UI state.
pub struct WireHarnessPanel {
    hits: HashMap<String, egui::Rect>,
    layout: ColumnLayout,
    columns: Vec<ColumnSpec>,
    /// The connection whose hover highlight is live, so leaving the rows (or
    /// moving to another row) ends it exactly once.
    hovered: Option<String>,
    /// The connection whose length form is open (the tree is hidden while it
    /// is).
    editing: Option<String>,
}

impl Default for WireHarnessPanel {
    fn default() -> Self {
        Self::new()
    }
}

impl WireHarnessPanel {
    pub fn new() -> Self {
        Self {
            hits: HashMap::new(),
            layout: ColumnLayout::default(),
            columns: Vec::new(),
            hovered: None,
            editing: None,
        }
    }

    /// Draw the panel. Snapshots the block + report, draws the header and the
    /// column tree, then applies at most one deferred engine mutation — the
    /// shared panel pattern.
    pub fn show(&mut self, ui: &mut egui::Ui, state: &mut EngineState) {
        self.hits.clear();
        self.hits.insert("panel:clip".into(), ui.clip_rect());
        if let Err(reason) = state.history.block_readable(brep_render::unreadable::WIRE_HARNESS) {
            ui.label(reason);
            return;
        }

        let harness = state.wire_harness_state();
        let empty = WireHarnessReport::default();
        let report = state.wire_harness_report().cloned().unwrap_or(empty);
        let endpoints = endpoint_choices(&report);
        let routed = report.routes.iter().filter(|route| route.feasible).count();

        // --- header -----------------------------------------------------------
        let mut add_clicked = false;
        let mut bundles = harness.build_bundles;
        let mut bundles_changed = false;
        // Wrapped, so a narrow dock breaks the counts onto a second line
        // instead of clipping them.
        ui.horizontal_wrapped(|ui| {
            let add = ui
                .button("Add wire")
                .on_hover_text("Add a connection between two termination ports");
            self.hits.insert("wh:add".into(), add.rect);
            add_clicked = add.clicked();
            let toggle = ui
                .checkbox(&mut bundles, "Build bundles")
                .on_hover_text("Sweep a bundle solid along every routed segment (off keeps the routing only)");
            self.hits.insert("wh:bundles".into(), toggle.rect);
            bundles_changed = toggle.changed();
            ui.add(
                egui::Label::new(
                    egui::RichText::new(format!(
                        "{} connection{} | {} endpoint{} | {routed} routed",
                        harness.connections.len(),
                        if harness.connections.len() == 1 { "" } else { "s" },
                        endpoints.len(),
                        if endpoints.len() == 1 { "" } else { "s" },
                    ))
                    .weak(),
                )
                .wrap_mode(egui::TextWrapMode::Extend),
            );
        });
        for problem in &report.segment_problems {
            ui.label(crate::theme::data(problem).weak().color(hex(WARN_COLOR)));
        }
        // A bundle that is not simply there says why, on its own line, with the
        // kernel's whole sentence on hover. `bundles-off` is a choice rather than
        // a problem and says nothing; `built` has nothing to say.
        for bundle in &report.bundles {
            let (word, colour) = match bundle.status {
                BundleStatus::Built | BundleStatus::BundlesOff => continue,
                BundleStatus::TightBend => ("bend too tight for the bundle", WARN_COLOR),
                BundleStatus::BuildFailed => ("the bundle could not be swept", ERROR_COLOR),
            };
            let line = ui
                .label(
                    crate::theme::data(format!("{}: no bundle solid — {word}", bundle.segment_id))
                        .weak()
                        .color(hex(colour)),
                )
                .on_hover_text(&bundle.error);
            self.hits
                .insert(format!("wh:bundle:{}", bundle.segment_id), line.rect);
        }
        ui.add_space(2.0);

        // --- the length form, when one is open --------------------------------
        if let Some(id) = self.editing.clone() {
            match harness.connections.iter().find(|connection| connection.id == id) {
                Some(connection) => {
                    let route = report.routes.iter().find(|route| route.connection_id == id);
                    self.show_length_form(ui, state, connection, route);
                    return;
                }
                None => self.editing = None, // removed (undo, another edit)
            }
        }

        // --- the tree ---------------------------------------------------------
        self.sync_columns(&endpoints);
        let rows: Vec<RowNode> = harness
            .connections
            .iter()
            .map(|connection| {
                let route = report
                    .routes
                    .iter()
                    .find(|route| route.connection_id == connection.id);
                let (status_text, status_color, tooltip) = match route {
                    Some(route) if route.feasible && route.set_length.is_some() => {
                        ("Held", ROUTED_COLOR, "routed at its set length".to_string())
                    }
                    Some(route) if route.feasible => ("Routed", ROUTED_COLOR, String::new()),
                    Some(route) => (status_word(route.status), status_color(route.status), route.message.clone()),
                    None => ("Not routed", WARN_COLOR, "the model has not run yet".to_string()),
                };
                RowNode::new(&connection.id)
                    .cell(NAME, Value::String(connection.name.clone()))
                    .cell(FROM, Value::String(label_for(&endpoints, &connection.from)))
                    .cell(TO, Value::String(label_for(&endpoints, &connection.to)))
                    .cell(DIAMETER, Value::from(connection.diameter))
                    .cell(LENGTH, Value::String(length_cell_text(connection, route)))
                    .cell(
                        STATUS,
                        serde_json::json!([{ "glyph": status_text, "color": status_color, "tooltip": tooltip }]),
                    )
                    .actions(vec![
                        RowAction::new(EDIT_LENGTH, "Wire length\u{2026}")
                            .tooltip("Fix this wire's length: the route takes up the slack"),
                        RowAction::new(REMOVE, "Remove wire")
                            .tooltip("Delete this connection")
                            .destructive(),
                    ])
            })
            .collect();
        let spec = ColumnTreeSpec {
            id: "wire-harness",
            columns: &self.columns,
            root_label: Some("Wires"),
            root_cells: None,
            empty_hint: Some(
                "(no connections — add ports, attach spline ends to them, then Add wire)",
            ),
            hits_prefix: "wh:",
            drag_rows: false,
        };
        let out = column_tree::column_tree(ui, &spec, &mut self.layout, &rows, Some(&mut self.hits));

        // --- hover → viewport highlight -----------------------------------------
        if out.hovered != self.hovered {
            match &out.hovered {
                Some(id) => state.wire_harness_hover_connection(id),
                None => state.wire_harness_hover_end(),
            }
            self.hovered = out.hovered.clone();
        }

        // --- act on what the widget reported (at most one mutation) ------------
        if add_clicked {
            let terminations: Vec<&str> = endpoints
                .iter()
                .filter(|choice| choice.termination)
                .map(|choice| choice.id.as_str())
                .collect();
            let from = terminations.first().copied().unwrap_or("");
            let to = terminations.get(1).or(terminations.first()).copied().unwrap_or("");
            state.wire_harness_add_connection(from, to, 1.0);
            return;
        }
        if bundles_changed {
            state.wire_harness_set_build_bundles(bundles);
            return;
        }
        if let Some(id) = &out.double_clicked {
            self.editing = Some(id.clone());
            return;
        }
        if let Some(click) = out.actions.first() {
            if click.action == EDIT_LENGTH {
                self.editing = Some(click.row_id.clone());
                return;
            }
            if click.action == REMOVE {
                if let Err(error) = state.wire_harness_remove_connection(&click.row_id) {
                    state.push_notice(error);
                }
            }
            return;
        }
        if let Some(edit) = out.edits.first() {
            let patch = match edit.column.as_str() {
                NAME => ConnectionPatch {
                    name: Some(edit.value.as_str().unwrap_or("").to_string()),
                    ..Default::default()
                },
                FROM => ConnectionPatch {
                    from: Some(id_for(&endpoints, edit.value.as_str().unwrap_or(""))),
                    ..Default::default()
                },
                TO => ConnectionPatch {
                    to: Some(id_for(&endpoints, edit.value.as_str().unwrap_or(""))),
                    ..Default::default()
                },
                DIAMETER => ConnectionPatch {
                    diameter: edit.value.as_f64(),
                    ..Default::default()
                },
                _ => return,
            };
            if let Err(error) = state.wire_harness_update_connection(&edit.row_id, &patch) {
                state.push_notice(error);
            }
        }
    }

    /// Rebuild the column specs when the endpoint choices change (the two
    /// port dropdowns list the current termination ports).
    fn sync_columns(&mut self, endpoints: &[EndpointChoice]) {
        let options: Vec<String> = endpoints
            .iter()
            .filter(|choice| choice.termination)
            .map(|choice| choice.label.clone())
            .collect();
        let same = self
            .columns
            .iter()
            .find(|column| column.key == FROM)
            .is_some_and(|column| column.kind == CellKind::Choice { options: options.clone() });
        if same {
            return;
        }
        // What a wire IS comes first, so the default (narrow) docked pane
        // shows it without scrolling: its name, its length — for a held wire
        // the set length and the slack in one cell — and its status. The ends
        // and the diameter, edited once and read rarely, follow.
        self.columns = vec![
            ColumnSpec::new(NAME, "Wire", CellKind::Text).width(70.0),
            ColumnSpec::new(LENGTH, "Length", CellKind::ReadOnly).width(160.0),
            ColumnSpec::new(STATUS, "Status", CellKind::Badges).width(90.0),
            ColumnSpec::new(FROM, "From", CellKind::Choice { options: options.clone() }).width(110.0),
            ColumnSpec::new(TO, "To", CellKind::Choice { options }).width(110.0),
            ColumnSpec::new(DIAMETER, "Dia", CellKind::Numeric { step: 0.1 }).width(60.0),
            ColumnSpec::new(ACTIONS, "", CellKind::Actions { label: "\u{22EF}".into() }).width(30.0),
        ];
    }

    /// The standard form for one wire's length: Length (Free / Fixed), Set
    /// length and Min bend radius (both expression fields), with the reported
    /// length, set length and slack under the title and the route's refusal as
    /// the banner. Every committed change is one engine patch.
    fn show_length_form(
        &mut self,
        ui: &mut egui::Ui,
        state: &mut EngineState,
        connection: &WireHarnessConnection,
        route: Option<&RouteResult>,
    ) {
        let fixed = connection.length.is_some();
        let mut params = serde_json::json!({
            "mode": if fixed { MODE_FIXED } else { MODE_FREE },
            "length": connection.length.clone().unwrap_or(Value::Null),
            "bendRadius": connection.bend_radius.clone().unwrap_or(Value::Null),
        });
        let field = |key: &str, label: &str, kind: FieldKind| FormField {
            path: vec![key.to_string()],
            label: label.to_string(),
            group: "Length".to_string(),
            kind,
        };
        let fields = vec![
            field(
                "mode",
                "Length",
                FieldKind::Enum {
                    variants: vec![MODE_FREE.into(), MODE_FIXED.into()],
                    labels: vec!["Free (as routed)".into(), "Fixed (set length)".into()],
                },
            ),
            field("length", "Set length (mm)", FieldKind::Scalar { step: 1.0 }),
            field("bendRadius", "Min bend radius (mm)", FieldKind::Scalar { step: 0.5 }),
        ];
        let hidden: std::collections::HashSet<String> = if fixed {
            Default::default()
        } else {
            ["length".to_string(), "bendRadius".to_string()].into_iter().collect()
        };
        let title = format!("{} \u{2014} wire length", display_name(connection));
        let subtitle = length_summary(route);
        let refused = route.filter(|route| !route.feasible && !route.message.is_empty());
        let banner = match refused {
            Some(route) => Some(crate::form_view::FormBanner::error(&route.message, hex(ERROR_COLOR))),
            None if fixed => Some(crate::form_view::FormBanner::note(
                "The wire sags between its ports (downwards) so its length is the set length.",
                ui.visuals().weak_text_color(),
            )),
            None => None,
        };
        let spec = crate::form_view::FormViewSpec {
            title: &title,
            subtitle: Some(&subtitle),
            fields: &fields,
            hidden: Some(&hidden),
            help: None,
            banner,
            trailing: None,
            extra: None,
            exit_label: "Back to wires",
            rollback: false,
            hits_prefix: "wh:form:",
            read_only: None,
            picking: None,
        };
        let out = crate::form_view::form_view(ui, &spec, &mut params, Some(&mut self.hits));
        if out.exit_clicked {
            self.editing = None;
            return;
        }
        if !out.changed {
            return;
        }
        let mode = params["mode"].as_str().unwrap_or(MODE_FREE);
        let patch = if mode == MODE_FREE {
            if !fixed {
                return;
            }
            ConnectionPatch { length: Some(Value::Null), ..Default::default() }
        } else if !fixed {
            // Fixing a free wire starts it at its routed length, rounded up to
            // the next 0.1 mm: held as drawn until the user types a length.
            let start = route
                .and_then(|route| route.length)
                .map(|length| (length * 10.0).ceil() / 10.0)
                .unwrap_or(100.0);
            ConnectionPatch { length: Some(serde_json::json!(start)), ..Default::default() }
        } else {
            ConnectionPatch {
                length: (params["length"] != connection.length.clone().unwrap_or(Value::Null))
                    .then(|| params["length"].clone()),
                bend_radius: (params["bendRadius"] != connection.bend_radius.clone().unwrap_or(Value::Null))
                    .then(|| params["bendRadius"].clone()),
                ..Default::default()
            }
        };
        if let Err(error) = state.wire_harness_update_connection(&connection.id, &patch) {
            state.push_notice(error);
        }
    }

    /// The per-frame widget rects for the headed verifier, as `[x, y, w, h]`
    /// like every other `__brep*Hit` map (`wh:add`, `wh:bundles`, `panel:clip`,
    /// and the column tree's `wh:row:{id}` / `wh:cell:{id}:{column}` /
    /// `wh:menu:{id}` keys).
    pub fn hits_json(&self) -> String {
        crate::automation::hit_rects::hits_json(&self.hits)
    }

    /// Drop the published rects: the dock calls this for a pane it did not
    /// draw this frame (`DockState::ui`), whose widgets are not on screen.
    pub fn clear_hits(&mut self) {
        self.hits.clear();
    }
}

/// One endpoint dropdown choice: the port id, the text shown for it, and
/// whether it is a termination (only those are offered as wire ends).
#[derive(Debug, Clone, PartialEq)]
struct EndpointChoice {
    id: String,
    label: String,
    termination: bool,
}

/// The endpoint choices from the report: every connection point, shown by its
/// ADDRESS. The address IS the identity now — `J1.VCC`, `ACOMP3:J1.VCC` — so
/// it is unique by construction and needs no disambiguation.
fn endpoint_choices(report: &WireHarnessReport) -> Vec<EndpointChoice> {
    report
        .endpoints
        .iter()
        .map(|endpoint| EndpointChoice {
            id: endpoint.id.clone(),
            label: endpoint.id.clone(),
            termination: endpoint.kind == PortKind::Termination,
        })
        .collect()
}

/// The dropdown text for a stored port id: its label, or the raw id when the
/// port is not in the model (so a dangling reference stays visible, and the
/// status column says why it is unrouted).
fn label_for(endpoints: &[EndpointChoice], id: &str) -> String {
    endpoints
        .iter()
        .find(|choice| choice.id == id)
        .map(|choice| choice.label.clone())
        .unwrap_or_else(|| id.to_string())
}

/// The port id behind a dropdown text (an empty choice clears the endpoint).
fn id_for(endpoints: &[EndpointChoice], label: &str) -> String {
    endpoints
        .iter()
        .find(|choice| choice.label == label)
        .map(|choice| choice.id.clone())
        .unwrap_or_else(|| label.to_string())
}

/// A wire's name, else its id.
fn display_name(connection: &WireHarnessConnection) -> String {
    if connection.name.trim().is_empty() {
        connection.id.clone()
    } else {
        connection.name.clone()
    }
}

/// The Set cell: the evaluated set length, the stored expression when the
/// run could not read it, or a dash for a free wire.
/// The row's Length cell. A free wire: its routed length (`10`). A held wire:
/// its set length and the slack it takes up (`11 mm, +1 slack`; the
/// Status badge reads Held). A wire
/// whose set length is refused: the set length and the route it could not
/// meet (`9 mm set, route 10`), the Status badge saying why. A set length that
/// cannot be read: the text as typed.
fn length_cell_text(connection: &WireHarnessConnection, route: Option<&RouteResult>) -> String {
    let routed = route.and_then(|route| route.length);
    let Some(written) = &connection.length else {
        return routed.map(format_length).unwrap_or_else(|| "\u{2014}".to_string());
    };
    match (route.and_then(|route| route.set_length), route) {
        (Some(set), Some(route)) if route.feasible => {
            format!("{} mm, +{} slack", format_length(set), format_length(route.slack.unwrap_or(0.0)))
        }
        (Some(set), Some(route)) => match route.taut_length.or(routed) {
            Some(taut) => format!("{} mm set, route {}", format_length(set), format_length(taut)),
            None => format!("{} mm set", format_length(set)),
        },
        _ => match written {
            Value::String(text) => format!("set {text}"),
            value => format!("set {value}"),
        },
    }
}

/// `Reported 11 mm · set 11 mm · slack 1 mm` — what the form's subtitle says.
fn length_summary(route: Option<&RouteResult>) -> String {
    let Some(route) = route else {
        return "not routed yet".to_string();
    };
    let mut parts = vec![match route.length {
        Some(length) => format!("Reported {} mm", format_length(length)),
        None => "Reported \u{2014}".to_string(),
    }];
    if let Some(set) = route.set_length {
        parts.push(format!("set {} mm", format_length(set)));
    }
    if let Some(slack) = route.slack {
        parts.push(format!("slack {} mm", format_length(slack)));
    }
    parts.join(" \u{00b7} ")
}

fn status_word(status: RouteStatus) -> &'static str {
    match status {
        RouteStatus::Routed => "Routed",
        RouteStatus::MissingEndpoint => "Missing port",
        RouteStatus::WaypointEndpoint => "Waypoint end",
        RouteStatus::SameEndpoint => "Same port",
        RouteStatus::NoSegments => "No splines",
        RouteStatus::NoRoute => "No route",
        RouteStatus::PortReuse => "Port reused",
        RouteStatus::LengthShort => "Too short",
        RouteStatus::LengthConflict => "Length conflict",
        RouteStatus::LengthBend => "Bend too tight",
        RouteStatus::LengthInvalid => "Bad length",
    }
}

fn status_color(status: RouteStatus) -> &'static str {
    match status {
        RouteStatus::Routed => ROUTED_COLOR,
        RouteStatus::MissingEndpoint | RouteStatus::SameEndpoint | RouteStatus::NoSegments => WARN_COLOR,
        RouteStatus::WaypointEndpoint
        | RouteStatus::NoRoute
        | RouteStatus::PortReuse
        | RouteStatus::LengthShort
        | RouteStatus::LengthConflict
        | RouteStatus::LengthBend
        | RouteStatus::LengthInvalid => ERROR_COLOR,
    }
}

/// A routed length with two decimals and no trailing zeros (`12.5`, `8`).
fn format_length(length: f64) -> String {
    brep_render::formatting::compact_decimal(length, 2)
}

/// A constant `#rrggbb` as a colour (black for a malformed one, as before).
fn hex(text: &str) -> egui::Color32 {
    crate::color::parse_hex_color(text).unwrap_or(egui::Color32::BLACK)
}


/// The hit keys this panel publishes (see `automation::hit_keys`).
pub static HIT_KEYS: &[HitKeyDoc] = &[
    HitKeyDoc { panel: "wireharness", prefix: "wh:add", meaning: "add a connection", command: Some("wire_harness_add_connection") },
    HitKeyDoc { panel: "wireharness", prefix: "wh:bundles", meaning: "toggle bundle solids", command: Some("wire_harness_set_build_bundles") },
    HitKeyDoc { panel: "wireharness", prefix: "wh:bundle:", meaning: "a bundle's status line (hover for the reason)", command: None },
    HitKeyDoc { panel: "wireharness", prefix: "wh:form:", meaning: "the open wire-length form (`wh:form:field:mode`, `…:length`, `…:bendRadius`, `wh:form:return`)", command: Some("wire_harness_update_connection") },
    HitKeyDoc { panel: "wireharness", prefix: "panel:clip", meaning: "the visible region of the pane", command: None },
    HitKeyDoc { panel: "wireharness", prefix: "wh:", meaning: "a connection row control", command: Some("wire_harness_update_connection") },
];
