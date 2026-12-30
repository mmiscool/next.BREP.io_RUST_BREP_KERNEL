//! Native translations of board rule areas and via manufacturing settings.
use super::{Expr, field, layer, scalar, unsupported, xy};
use crate::{
    Uuid,
    board::{Board, RuleArea, RuleAreaRestrictions, ViaProtection},
};

pub(super) fn via_treatment(protection: &mut ViaProtection, item: &Expr) -> Result<(), String> {
    let target = match item.head() {
        "capping" => &mut protection.capping,
        "filling" => &mut protection.filling,
        _ => unreachable!(),
    };
    if target.is_some() {
        return Err(format!("duplicate via treatment '{}'", item.head()));
    }
    *target = Some(if scalar(item, "yes") {
        true
    } else if scalar(item, "no") {
        false
    } else {
        return Err(format!(
            "invalid '{}' via treatment: expected yes or no",
            item.head()
        ));
    });
    Ok(())
}

pub(super) fn rule_area(item: &Expr, board: &Board) -> Result<RuleArea, String> {
    let name = item.child("name").map_or("", |node| node.arg(1));
    let name_error = |why: String| format!("KiCad rule area '{name}': {why}");
    let read = || -> Result<RuleArea, String> {
        for node in item.list().iter().skip(1) {
            match node.head() {
                "layer"
                | "layers"
                | "uuid"
                | "name"
                | "hatch"
                | "keepout"
                | "polygon"
                | "placement"
                | "connect_pads"
                | "min_thickness"
                | "locked"
                | "filled_areas_thickness" => {}
                // KiCad writes these dormant pour settings on rule areas
                // when it saves the board.
                "fill"
                    if node.list().iter().skip(1).all(|option| {
                        matches!(
                            option.head(),
                            "thermal_gap" | "thermal_bridge_width" | "island_removal_mode"
                        )
                    }) => {}
                "net" if scalar(node, "0") || scalar(node, "") => {}
                "net_name" if scalar(node, "") => {}
                _ => return Err(unsupported(node, "rule area")),
            }
        }
        let layers = match (item.child("layer"), item.child("layers")) {
            (Some(node), None) if node.list().len() == 2 => {
                vec![layer(node.arg(1), board.layer_count)?]
            }
            (None, Some(node)) if scalar(node, "*.Cu") => (0..board.layer_count).collect(),
            (None, Some(node)) => node
                .list()
                .iter()
                .skip(1)
                .map(|atom| layer(atom.atom(), board.layer_count))
                .collect::<Result<_, _>>()?,
            _ => return Err("expected one copper layer or layer list".into()),
        };
        let keepout = item.required("keepout")?;
        let mut flags = RuleAreaRestrictions::default();
        let mut names = std::collections::BTreeSet::new();
        for flag in keepout.list().iter().skip(1) {
            let destination = match flag.head() {
                "tracks" => &mut flags.tracks,
                "vias" => &mut flags.vias,
                "pads" => &mut flags.pads,
                "copperpour" => &mut flags.copperpour,
                "footprints" => &mut flags.footprints,
                _ => return Err(unsupported(flag, "keepout")),
            };
            if !names.insert(flag.head()) {
                return Err(format!("duplicate keepout flag '{}'", flag.head()));
            }
            *destination = if scalar(flag, "not_allowed") {
                true
            } else if scalar(flag, "allowed") {
                false
            } else {
                return Err(format!("invalid keepout flag '{}'", flag.head()));
            };
        }
        let disabled_placement = item
            .child("placement")
            .map(|node| {
                // Whether it is on is kept beside the area ([`super::kept`]).
                let enabled = node.required("enabled")?;
                if !scalar(enabled, "no") && !scalar(enabled, "yes") {
                    return Err("automatic placement is neither on nor off".into());
                }
                let mut fields = std::collections::BTreeMap::new();
                for arg in node
                    .list()
                    .iter()
                    .skip(1)
                    .filter(|arg| arg.head() != "enabled")
                {
                    if arg.head().is_empty()
                        || arg.list().len() != 2
                        || !arg
                            .head()
                            .bytes()
                            .all(|b| b.is_ascii_alphanumeric() || b == b'_')
                        || !matches!(&arg.list()[1], Expr::Atom(_))
                        || fields
                            .insert(arg.head().to_owned(), arg.arg(1).to_owned())
                            .is_some()
                    {
                        return Err(unsupported(arg, "disabled placement"));
                    }
                }
                Ok(fields)
            })
            .transpose()?;
        if item
            .list()
            .iter()
            .filter(|expr| expr.head() == "polygon")
            .count()
            != 1
        {
            return Err("expected one polygon".into());
        }
        let outline = item
            .required("polygon")?
            .required("pts")?
            .list()
            .iter()
            .skip(1)
            .map(xy)
            .collect::<Result<_, _>>()?;
        let area = RuleArea {
            id: Uuid::parse_str(field(item, "uuid")?).map_err(|_| "invalid UUID")?,
            name: name.to_owned(),
            layers,
            outline,
            restrictions: flags,
            disabled_placement,
        };
        area.validate(board.layer_count)?;
        Ok(area)
    };
    read().map_err(name_error)
}
