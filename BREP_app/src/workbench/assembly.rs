//! Creatable set: the shared building blocks (sketch `S` / datum `D` / plane
//! `P`) plus the ASSEMBLY COMPONENT (`ACOMP`) — in-context sketches on
//! component faces are an allowed reference use, so S/D/P stay
//! creatable here. Everything else (modeling + sheet metal) is filtered out of
//! the creation UI; the history itself stays fully visible/editable regardless
//! of workbench (standing rule).
//!
//! Claims the two assembly panels (Assembly Structure tree + Assembly
//! Constraints), which therefore show ONLY under Assembly (and "All").

use super::{ButtonState, FeatureInfo, Workbench, WorkbenchButton};

/// The Assembly Structure tree panel's id (claim + registration key).
/// The Assembly Constraints panel's id (the requirements-§5 record id).
pub const CONSTRAINTS_PANEL_ID: &str = "assemblyConstraints";
/// The BOM panel's id (the columned parts list).
pub const BOM_PANEL_ID: &str = "assemblyBom";

/// Datum / Plane / Sketch / Component (`ACOMP`) / Pattern Component (`APAT`)
/// and the weld types (the Welding tab).
fn includes(feature: &FeatureInfo<'_>) -> bool {
    super::welding::is_weld_type(feature.type_code)
        || matches!(feature.type_code, "S" | "D" | "P" | "ACOMP" | "APAT" | "WELDMENT.CUT")
}

/// Add Component's id — named because the shell arm that answers for it and
/// the PCB row that borrows it both refer to one button, not to a spelling.
pub const ADD_COMPONENT_BUTTON_ID: &str = "assembly.add_component";

// The feature command already provides insertion wherever ACOMP is creatable.
// Keep the borrowed insertion action for PCB, whose feature palette omits ACOMP.
fn needs_component_button(state: &ButtonState<'_>) -> bool {
    !super::includes_feature(&state.engine.settings.workbench, "ACOMP")
}

// Keep All's full toolbar on one row, as for Draft Analysis.
fn offer_links(state: &ButtonState<'_>) -> bool {
    state.engine.settings.workbench != "all" && !state.engine.any_sketch_mode()
}

/// The assembly toolbar tools. A click surfaces the button id out of the
/// toolbar to the shell: `"assembly.add_component"` opens the insert-component
/// modal (the same `FileAction::InsertComponent` flow the ACOMP palette pick
/// routes through), `"assembly.auto_constrain"` opens the inference window and
/// scans the current placement, and `"assembly.interference"`
/// runs the engine's pairwise check and opens the results window. Like every workbench button,
/// "All" carries them automatically via the deduped union. PCB BORROWS the
/// first of them ([`super::BORROWED`]), which is why this is a named array:
/// [`ADD_COMPONENT`] points INTO it rather than beside it.
static BUTTONS: [WorkbenchButton; 10] = [
    WorkbenchButton {
        id: ADD_COMPONENT_BUTTON_ID,
        // The same placed-instance artwork as Assembly Component.
        glyph: "\u{E058}",
        ribbon_path: "Home/Assembly/Add component", size: crate::workbench::CommandSize::Large, tooltip: "Add component (insert a part from the library or a saved model)",
        when: Some(needs_component_button),
        pressed: None,
        disabled: None,
        caption: None,
        menu: &[],
    },
    WorkbenchButton {
        id: "assembly.step_parts_library",
        // Library books and a solid part, drawn from the SVG catalog.
        glyph: "\u{1F4DA}",
        ribbon_path: "Home/Assembly/step.parts library", size: crate::workbench::CommandSize::Large, tooltip: "step.parts library — browse & import an online STEP part as a component",
        when: None,
        pressed: None,
        disabled: None,
        caption: None,
        menu: &[],
    },
    WorkbenchButton {
        id: "assembly.reference_sets", glyph: "\u{E120}",
        ribbon_path: "Home/Linking/Reference sets", size: crate::workbench::CommandSize::Large,
        tooltip: "Group construction bodies or show sets on a component",
        when: Some(offer_links), pressed: None, disabled: None, caption: None, menu: &[],
    },
    WorkbenchButton {
        id: "assembly.link_geometry", glyph: "\u{E121}",
        ribbon_path: "Home/Linking/Link geometry", size: crate::workbench::CommandSize::Large,
        tooltip: "Copy a body into another component",
        when: Some(offer_links), pressed: None, disabled: None, caption: None, menu: &[],
    },
    WorkbenchButton {
        id: "assembly.create_linked_part", glyph: "\u{E124}",
        ribbon_path: "Home/Linking/Create linked part", size: crate::workbench::CommandSize::Large,
        tooltip: "Create a part from assembly or component geometry",
        when: Some(offer_links), pressed: None, disabled: None, caption: None, menu: &[],
    },
    WorkbenchButton {
        id: "assembly.create_members", glyph: "\u{E125}",
        ribbon_path: "Home/Linking/Create members", size: crate::workbench::CommandSize::Large,
        tooltip: "Build linked structural members from sketch lines",
        when: Some(offer_links), pressed: None, disabled: None, caption: None, menu: &[],
    },
    WorkbenchButton {
        id: "assembly.cutout", glyph: "\u{E122}",
        ribbon_path: "Home/Linking/Cutout", size: crate::workbench::CommandSize::Large,
        tooltip: "Link mounting bodies from CUT OUT and add or subtract them",
        when: Some(offer_links), pressed: None, disabled: None, caption: None, menu: &[],
    },
    WorkbenchButton {
        id: "assembly.links", glyph: "\u{E123}",
        ribbon_path: "Home/Linking/Link manager", size: crate::workbench::CommandSize::Large,
        tooltip: "Review and update linked bodies",
        when: Some(offer_links), pressed: None, disabled: None, caption: None, menu: &[],
    },
    WorkbenchButton {
        id: "assembly.auto_constrain",
        // Our own artwork (U+E067): two parts closing on a shared axis with the
        // inference spark. Catalogued SVG, like every picture the app draws.
        glyph: "\u{E067}",
        ribbon_path: "Home/Assembly/Auto constraints", size: crate::workbench::CommandSize::Large, tooltip: "Auto constraints \u{2014} infer mates (concentric, touch align, coincident) from where the components already sit",
        when: None,
        pressed: None,
        disabled: None,
        caption: None,
        menu: &[],
    },
    WorkbenchButton {
        id: "assembly.interference",
        // Intersecting solid instances with the overlap highlighted red.
        glyph: "\u{2229}",
        ribbon_path: "Home/Assembly/Interference check", size: crate::workbench::CommandSize::Large, tooltip: "Interference check (pairwise intersect)",
        when: None,
        pressed: None,
        disabled: None,
        caption: None,
        menu: &[],
    },
];

/// The ADD COMPONENT button ITSELF — the one declaration, lent to the PCB
/// workbench through [`super::BORROWED`]. A borrower shows THIS button, not a
/// copy of it, so the id, the picture, the tooltip and the shell arm that
/// answers for it cannot drift apart.
pub static ADD_COMPONENT: &WorkbenchButton = &BUTTONS[0];

/// Modeling borrows this command to edit sets in a standalone part.
pub static REFERENCE_SETS: &WorkbenchButton = &BUTTONS[2];

/// The assembly panels this workbench claims (claim-based visibility —
/// unclaimed panels stay visible everywhere; these show only here + All).
static PANELS: &[&str] = &[CONSTRAINTS_PANEL_ID, BOM_PANEL_ID, super::pmi::PANEL_ID];

pub static ASSEMBLY: Workbench = Workbench {
    id: "assembly",
    label: "Assembly",
    glyph: "\u{E064}",
    includes,
    buttons: &BUTTONS,
    panels: PANELS,
};
