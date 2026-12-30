use super::Expr;
use crate::board::stackup::{
    CopperLayerType, Dielectric, DielectricKind, EdgeConnector, Layers, Settings, Stackup,
};
use crate::board::{COPPER_THICKNESS, MASK_OVER_COPPER, SUBSTRATE_THICKNESS, layer_name};
use std::collections::BTreeSet;

/// The physical stack, with its manufacturing settings and any inferred masks.
pub(super) fn read(
    setup: &Expr,
    thickness: f64,
    copper_count: u8,
    colours: &mut std::collections::BTreeMap<String, String>,
) -> Result<(Option<Stackup>, Settings, Vec<String>), String> {
    let Some(stackup) = setup.child("stackup") else {
        if super::um(thickness) != SUBSTRATE_THICKNESS || copper_count != 2 {
            return Err("a non-default PCB needs its explicit physical stackup".into());
        }
        return Ok((None, Settings::default(), Vec::new()));
    };
    let mut warnings = Vec::new();
    let mut settings = Settings::default();
    if setup
        .list()
        .iter()
        .filter(|item| item.head() == "stackup")
        .count()
        != 1
    {
        return Err("PCB setup has more than one stackup".into());
    }

    let mut expected = vec![
        ("F.SilkS".into(), Some("Top Silk Screen"), false),
        ("F.Paste".into(), Some("Top Solder Paste"), false),
        // KiCad keeps a stackup that lists no solder mask; the board's
        // declared thickness then decides it (below).
        ("F.Mask".into(), Some("Top Solder Mask"), false),
    ];
    for index in 0..copper_count {
        if index > 0 {
            expected.push((format!("dielectric {index}"), None, true));
        }
        expected.push((layer_name(index, copper_count), Some("copper"), true));
    }
    expected.extend([
        ("B.Mask".into(), Some("Bottom Solder Mask"), false),
        ("B.Paste".into(), Some("Bottom Solder Paste"), false),
        ("B.SilkS".into(), Some("Bottom Silk Screen"), false),
    ]);
    let mut expected = expected.into_iter().peekable();
    let mut seen_settings = BTreeSet::new();
    let mut mask_listed = [false; 2];
    let mut layers = Layers {
        copper_nm: Vec::new(),
        dielectric: Vec::new(),
        mask_nm: [0; 2],
    };
    for item in stackup.list().iter().skip(1) {
        let kind = item.head();
        if kind != "layer" {
            if item.list().len() != 2 || !seen_settings.insert(kind) {
                return Err(format!("ambiguous PCB stackup setting '{kind}'"));
            }
            read_setting(&mut settings, kind, item.arg(1))?;
            continue;
        }
        let name = item.arg(1);
        while expected
            .peek()
            .is_some_and(|(layer, _, required)| layer != name && !required)
        {
            expected.next();
        }
        let Some((layer, description, required)) = expected.next() else {
            return Err(format!("unexpected layer '{name}' in the PCB stackup"));
        };
        if layer != name {
            return Err(format!("expected stackup layer '{layer}', found '{name}'"));
        }
        let kind = item.required("type")?.arg(1);
        let mask = matches!(name, "F.Mask" | "B.Mask");
        let dielectric = match (description, kind) {
            (None, "core") => Some(DielectricKind::Core),
            (None, "prepreg") => Some(DielectricKind::Prepreg),
            (Some(wanted), actual) if wanted == actual => None,
            _ => {
                return Err(format!(
                    "unsupported type '{kind}' for stackup layer '{name}'"
                ));
            }
        };
        let mut fields = BTreeSet::new();
        let mut material = None;
        let mut epsilon_r = None;
        let mut loss_tangent = None;
        let mut thickness_nm = None;
        for field in item.list().iter().skip(2) {
            let name_field = field.head();
            if !fields.insert(name_field) || field.list().len() != 2 {
                return Err(format!(
                    "stackup layer '{name}' has an ambiguous '{name_field}' setting"
                ));
            }
            match name_field {
                "type" => {}
                "thickness" if required || mask => {
                    thickness_nm = Some(exact_nm(field.number(1)?, name)?);
                }
                "material" if dielectric.is_some() => {
                    let value = field.arg(1);
                    if value != "Not specified" {
                        material = Some(value.to_owned());
                    }
                }
                "epsilon_r" if dielectric.is_some() => epsilon_r = Some(field.number(1)?),
                "loss_tangent" if dielectric.is_some() => loss_tangent = Some(field.number(1)?),
                "epsilon_r" if mask && field.number(1)? == 3.3 => {}
                "loss_tangent" if mask && field.number(1)? == 0. => {}
                "color"
                    if field.arg(1) == "Not specified"
                        && (mask || dielectric.is_some() || name.ends_with(".SilkS")) => {}
                "color" if (mask || dielectric.is_some() || name.ends_with(".SilkS")) && !field.arg(1).is_empty() => {
                    colours.insert(name.to_owned(), field.arg(1).to_owned());
                }
                _ => {
                    return Err(format!(
                        "unsupported '{name_field}' ({}) on stackup layer '{name}'",
                        field.arg(1)
                    ));
                }
            }
        }
        if required || mask {
            let thickness_nm = thickness_nm
                .ok_or_else(|| format!("stackup layer '{name}' is missing its thickness"))?;
            if let Some(kind) = dielectric {
                layers.dielectric.push(Dielectric {
                    kind,
                    thickness_nm,
                    material,
                    epsilon_r,
                    loss_tangent,
                });
            } else if mask {
                let side = usize::from(name == "B.Mask");
                layers.mask_nm[side] = thickness_nm;
                mask_listed[side] = true;
            } else {
                layers.copper_nm.push(thickness_nm);
            }
        }
    }
    if let Some((layer, _, _)) = expected.find(|(_, _, required)| *required) {
        return Err(format!("PCB stackup is missing layer '{layer}'"));
    }
    let missing: Vec<_> = (0..2).filter(|&side| !mask_listed[side]).collect();
    if !missing.is_empty() {
        // The board's declared thickness is kept: what the listed layers leave
        // of it is the unlisted mask, shared evenly (front first).
        let declared = exact_nm(thickness, "overall board")?;
        let listed: u64 = layers.copper_nm.iter().sum::<u64>()
            + layers.dielectric.iter().map(|layer| layer.thickness_nm).sum::<u64>()
            + layers.mask_nm.iter().sum::<u64>();
        let share = declared.saturating_sub(listed);
        let count = missing.len() as u64;
        if share < count {
            return Err(format!(
                "the PCB stackup lists no {} and the overall thickness {thickness} mm leaves no room for it ({:.6} mm listed)",
                mask_names(&missing),
                listed as f64 / 1e6
            ));
        }
        for (index, &side) in missing.iter().enumerate() {
            layers.mask_nm[side] = share / count + u64::from((index as u64) < share % count);
        }
        warnings.push(format!(
            "the PCB stackup lists no {}; the {:.6} mm between its layers and the board's {thickness} mm thickness was taken as {}",
            mask_names(&missing),
            share as f64 / 1e6,
            missing
                .iter()
                .map(|&side| format!("{} {:.6} mm", ["F.Mask", "B.Mask"][side], layers.mask_nm[side] as f64 / 1e6))
                .collect::<Vec<_>>()
                .join(" and ")
        ));
    }
    let stack = Stackup::try_from(layers)?;
    if exact_nm(thickness, "overall board")? != stack.finished_nm() {
        return Err(format!(
            "PCB overall thickness {thickness} mm does not match the physical stackup ({:.6} mm)",
            stack.finished_nm() as f64 / 1e6
        ));
    }
    Ok(((!matches_implicit_stack(&stack)).then_some(stack), settings, warnings))
}

fn read_setting(settings: &mut Settings, name: &str, value: &str) -> Result<(), String> {
    let unsupported = || format!("unsupported PCB stackup setting '{name}' ({value})");
    let enabled = || match value {
        "yes" => Ok(true),
        "no" => Ok(false),
        _ => Err(unsupported()),
    };
    match name {
        "copper_finish" => match value {
            "None" | "Not specified" => settings.copper_finish = None,
            finish if !finish.trim().is_empty() && !finish.chars().any(char::is_control) => {
                settings.copper_finish = Some(finish.to_owned());
            }
            _ => return Err(unsupported()),
        },
        "dielectric_constraints" => settings.dielectric_constraints = enabled()?,
        "edge_plating" => settings.edge_plating = enabled()?,
        "castellated_pads" => settings.castellated_pads = enabled()?,
        "edge_connector" => {
            settings.edge_connector = match value {
                "no" => EdgeConnector::None,
                "yes" => EdgeConnector::Yes,
                "bevelled" => EdgeConnector::Bevelled,
                _ => return Err(unsupported()),
            };
        }
        _ => return Err(unsupported()),
    }
    Ok(())
}

pub(super) fn copper_type(entry: &Expr) -> Result<CopperLayerType, String> {
    let kind = entry.arg(2);
    match kind {
        "signal" => Ok(CopperLayerType::Signal),
        "power" => Ok(CopperLayerType::Power),
        "mixed" => Ok(CopperLayerType::Mixed),
        "jumper" => Ok(CopperLayerType::Jumper),
        _ => Err(format!("unsupported copper layer type '{kind}' on '{}'", entry.arg(1))),
    }
}

fn mask_names(sides: &[usize]) -> String {
    sides
        .iter()
        .map(|&side| ["F.Mask", "B.Mask"][side])
        .collect::<Vec<_>>()
        .join(" or ")
}

pub(in crate::kicad) fn matches_implicit_stack(stack: &Stackup) -> bool {
    let layers = stack.layers();
    stack.layer_count() == 2
        && layers.copper_nm == [COPPER_THICKNESS as u64 * 1000; 2]
        && layers.mask_nm == [MASK_OVER_COPPER as u64 * 1000; 2]
        && layers.dielectric[0].kind == DielectricKind::Core
        && layers.dielectric[0].thickness_nm == SUBSTRATE_THICKNESS as u64 * 1000
        && layers.dielectric[0]
            .material
            .as_deref()
            .is_none_or(|value| value == "FR4")
        && layers.dielectric[0]
            .epsilon_r
            .is_none_or(|value| value == 4.5)
        && layers.dielectric[0]
            .loss_tangent
            .is_none_or(|value| value == 0.02)
}

fn exact_nm(mm: f64, name: &str) -> Result<u64, String> {
    let scaled = mm * 1e6;
    let rounded = scaled.round();
    if rounded <= 0. || (rounded - scaled).abs() > 0.00005 {
        return Err(format!(
            "'{name}' needs a positive thickness on the nanometre grid"
        ));
    }
    Ok(rounded as u64)
}
