//! Welds belong to the current part or assembly history.
//!
//! Welding is a workbench AND a command set: every weld type is a feature
//! whose schema puts its button on the one "Welding" ribbon tab ([`TAB`]), and
//! the workbenches in [`HOSTS`] (Modeling, Sheet Metal, Assembly, Welding — and
//! All, which sees everything) include every weld type ([`is_weld_type`]), so
//! the tab, the add-feature palette and the context bar offer welds there.
use super::{ButtonState, CommandSize, FeatureInfo, Workbench, WorkbenchButton};

/// The ribbon tab every weld type's button sits under.
pub const TAB: &str = "Welding";

/// The workbenches that offer weld features (and so show the Welding tab).
pub const HOSTS: [&str; 4] = ["modeling", "sheetMetal", "assembly", "welding"];

/// Whether `type_code` is a weld feature: the fillet weld `WELD`, or one of
/// the other kinds `WELD.<kind>`.
pub fn is_weld_type(type_code: &str) -> bool {
    brep_render::brep_kernel::is_weld_type(type_code)
}

pub static WELDING: Workbench = Workbench {
    id: "welding",
    label: "Welding",
    glyph: "\u{E12D}",
    includes: |feature: &FeatureInfo<'_>| {
        is_weld_type(feature.type_code)
            || matches!(feature.type_code, "FRAME" | "FRAME.BEND" | "FRAME.PLATE" | "WELDMENT.CUT" | "S" | "D" | "P" | "ACOMP" | "APAT")
    },
    buttons: &[
        WorkbenchButton {
            id:"welding.prepare_variant", glyph:"\u{E12E}", ribbon_path:"Welding/Preparation/Create prepared variant",
            size:CommandSize::Large, tooltip:"Make a linked manufacturing part from selected groove preparations",
            when:Some(|state: &ButtonState<'_>| state.engine.history_has_assembly()
                && state.engine.history.features().iter().any(|f| f["type"] == "WELD.GROOVE")),
            pressed:None, disabled:None, caption:None, menu:&[],
        },
        WorkbenchButton {
            id:"welding.prepared_parts", glyph:"\u{E12F}", ribbon_path:"Welding/Preparation/Prepared variants",
            size:CommandSize::Large, tooltip:"Open a prepared part or review its link status",
            when:Some(|state: &ButtonState<'_>| !state.engine.prepared_parts().is_empty()),
            pressed:None, disabled:None, caption:None, menu:&[],
        },
    ],
    panels: &[
        super::cam::PANEL_ID,
        super::pmi::PANEL_ID,
        super::assembly::CONSTRAINTS_PANEL_ID,
        super::assembly::BOM_PANEL_ID,
    ],
};
