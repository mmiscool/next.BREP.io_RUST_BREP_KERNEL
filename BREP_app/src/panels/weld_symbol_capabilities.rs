//! A read-only view of the shipped weld symbol resolver's capabilities.

use brep_render::brep_kernel::feature_pipeline::pmi::weld_symbol::literal;
use brep_render::pmi_weld_symbol::{Side, WeldSymbol};
use eframe::egui;
use serde::Serialize;
use serde_json::{json, Value};
use std::sync::OnceLock;

#[derive(Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub(crate) struct Matrix {
    rows: Vec<Row>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Row {
    kind: String,
    label: String,
    groove_shape: Option<String>,
    modes: [Mode; 2],
}

#[derive(Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
struct Mode {
    standard: &'static str,
    /// Null means the renderer uses its text leader for this weld kind.
    symbol: Option<Symbol>,
}

#[derive(Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct Symbol {
    glyph: String,
    sides: Vec<&'static str>,
    all_around: bool,
    field_weld: bool,
    size_example: String,
    run_example: String,
}

fn probe(standard: &'static str, kind: &str, params: &Value) -> Result<Mode, String> {
    let resolve = |side: &str| {
        WeldSymbol::from_params(
            &json!({"standard":standard, "side":side, "allAround":true, "fieldWeld":true}),
            kind,
            params,
            &literal,
            None,
        )
        .map_err(|error| format!("{kind} in {standard}: {error}"))
    };
    let Some(sample) = resolve("ARROW")? else {
        return Ok(Mode {
            standard,
            symbol: None,
        });
    };
    let glyph = serde_json::to_value(sample.glyph)
        .and_then(serde_json::from_value)
        .map_err(|error| error.to_string())?;
    let mut sides = Vec::new();
    if sample.side == Side::Arrow {
        sides.push("ARROW");
    }
    for (name, side) in [("OTHER", Side::Other), ("BOTH", Side::Both)] {
        if resolve(name)?.is_some_and(|symbol| symbol.side == side) {
            sides.push(name);
        }
    }
    Ok(Mode {
        standard,
        symbol: Some(Symbol {
            glyph,
            sides,
            all_around: sample.all_around,
            field_weld: sample.field_weld,
            size_example: sample.size,
            run_example: sample.length,
        }),
    })
}

fn build_matrix() -> Result<Matrix, String> {
    let catalogue = brep_render::features::feature_catalogue();
    let features = catalogue["features"]
        .as_array()
        .ok_or("Missing feature catalogue")?;
    let mut rows = Vec::new();
    for feature in features {
        let Some(kind) = feature["type"]
            .as_str()
            .filter(|kind| brep_render::brep_kernel::is_weld_type(kind))
        else {
            continue;
        };
        let fields = feature["inputParamsSchema"]
            .as_object()
            .ok_or("Missing weld feature fields")?;
        let mut params = Value::Object(
            fields
                .iter()
                .filter_map(|(key, field)| {
                    field
                        .get("default_value")
                        .map(|value| (key.clone(), value.clone()))
                })
                .collect(),
        );
        let shapes = if kind == "WELD.GROOVE" {
            fields
                .get("shape")
                .and_then(|shape| shape["options"].as_array())
                .ok_or("Missing groove shapes")?
                .iter()
                .map(|shape| shape.as_str().map(Some).ok_or("Invalid groove shape"))
                .collect::<Result<Vec<_>, _>>()?
        } else {
            vec![None]
        };
        let feature_label = brep_render::features::feature_plain_name(kind);
        for shape in shapes {
            let mut label = feature_label.clone();
            if let Some(shape) = shape {
                params["shape"] = json!(shape);
                label = format!("{label} · {}", shape.replace('_', " "));
            }
            rows.push(Row {
                kind: kind.into(),
                label,
                groove_shape: shape.map(str::to_owned),
                modes: [probe("AWS", kind, &params)?, probe("ISO", kind, &params)?],
            });
        }
    }
    Ok(Matrix { rows })
}

pub(crate) fn matrix() -> Result<&'static Matrix, &'static str> {
    static MATRIX: OnceLock<Result<Matrix, String>> = OnceLock::new();
    MATRIX
        .get_or_init(build_matrix)
        .as_ref()
        .map_err(String::as_str)
}

pub(super) fn show(ui: &mut egui::Ui) -> egui::Response {
    ui.collapsing("Weld symbol capabilities", |ui| match matrix() {
        Err(error) => {
            ui.label(error);
        }
        Ok(matrix) => {
            ui.small("Current renderer using feature defaults");
            egui::ScrollArea::vertical()
                .id_salt("weld-symbol-capabilities")
                .max_height(220.0)
                .show(ui, |ui| {
                    for row in &matrix.rows {
                        ui.collapsing(row.label.as_str(), |ui| {
                            for mode in &row.modes {
                                show_mode(ui, mode);
                            }
                        });
                    }
                });
        }
    })
    .header_response
}

fn show_mode(ui: &mut egui::Ui, mode: &Mode) {
    let Some(symbol) = &mode.symbol else {
        ui.label(format!("{} · Text leader", mode.standard));
        return;
    };
    ui.label(format!("{} · {}", mode.standard, symbol.glyph));
    ui.horizontal_wrapped(|ui| {
        ui.small(format!("Side choices · {}", symbol.sides.join(", ")));
        if symbol.all_around {
            ui.small("All-around mark");
        }
        if symbol.field_weld {
            ui.small("Field flag");
        }
    });
    ui.horizontal_wrapped(|ui| {
        if !symbol.size_example.is_empty() {
            ui.small(format!("Size example · {}", symbol.size_example));
        }
        if !symbol.run_example.is_empty() {
            ui.small(format!("Run example · {}", symbol.run_example));
        }
    });
}
