//! Defaults materialized by the KiCad 9 and 10 project editors when saving a board.
//! Only values that match the editor's defaults are redundant here.
//!
//! KiCad rewrites the board section of the .kicad_pro when its board editor saves,
//! but `kicad-cli pcb upgrade` leaves it alone, so a KiCad 10 board can sit beside
//! settings the KiCad 9 editor saved (and the reverse). A value that is the other
//! supported edition's default is accepted, and [`other_edition_defaults`] names it
//! so the import reports it instead of dropping it silently.

use serde_json::Value;

pub(super) fn check_project_rules(
    settings: &Value,
    edition: u8,
    refusals: &mut super::Refusals,
    file: &str,
) -> Result<(), String> {
    let settings = &settings["board"]["design_settings"];
    if let Some(exclusions) = settings.get("drc_exclusions")
        && !exclusions.as_array().is_some_and(Vec::is_empty)
    {
        refusals.note(file, || "drc_exclusions".into(), Err::<(), _>(
            "KiCad DRC exclusions are outside this import slice".into(),
        ))?;
    }
    let Some(severities) = settings.get("rule_severities") else {
        return Ok(());
    };
    let Some(severities) = refusals
        .note(file, || "rule_severities".into(), severities.as_object().ok_or_else(|| "invalid KiCad rule severities".to_owned()))?
    else {
        return Ok(());
    };
    for (rule, severity) in severities {
        if !severity.as_str().is_some_and(|value| {
            [edition, other(edition)]
                .iter()
                .any(|edition| default_severity(*edition, rule) == Some(value))
        }) {
            refusals.note(file, || format!("rule_severities {rule}"), Err::<(), _>(format!(
                "KiCad rule severity override for '{rule}' is outside this import slice"
            )))?;
        }
    }
    Ok(())
}

pub(super) fn board_rule(edition: u8, rule: &str, value: &Value) -> bool {
    edition_board_rule(edition, rule, value) || edition_board_rule(other(edition), rule, value)
}

fn other(edition: u8) -> u8 {
    if edition == 9 { 10 } else { 9 }
}

/// The warning for saved settings that are defaults of the other supported
/// KiCad edition only. KiCad keeps them as written; this import holds none of
/// them, so each is named.
pub(super) fn other_edition_defaults(settings: &Value, edition: u8) -> Option<String> {
    let settings = &settings["board"]["design_settings"];
    let theirs = other(edition);
    let mut keys = Vec::new();
    if let Some(severities) = settings["rule_severities"].as_object() {
        for (rule, severity) in severities {
            let severity = severity.as_str();
            if severity.is_some()
                && default_severity(edition, rule) != severity
                && default_severity(theirs, rule) == severity
            {
                keys.push(format!("rule_severities.{rule}"));
            }
        }
    }
    if let Some(rules) = settings["rules"].as_object() {
        for (rule, value) in rules {
            if matches!(rule.as_str(), "min_track_width" | "min_via_diameter" | "min_through_hole_diameter") {
                continue;
            }
            if !edition_board_rule(edition, rule, value) && edition_board_rule(theirs, rule, value) {
                keys.push(format!("rules.{rule}"));
            }
        }
    }
    (!keys.is_empty()).then(|| {
        format!(
            "KiCad {theirs} default settings in the .kicad_pro beside a KiCad {edition} board were not imported: {}",
            keys.join(", ")
        )
    })
}

fn edition_board_rule(edition: u8, rule: &str, value: &Value) -> bool {
    let expected = match rule {
        "max_error" => 0.005,
        "min_connection"
        | "min_groove_width"
        | "min_silk_clearance"
        | "solder_mask_to_copper_clearance" => 0.,
        "min_track_width" if edition == 9 => 0.,
        "min_microvia_diameter" | "min_track_width" => 0.2,
        "min_microvia_drill" => 0.1,
        "min_resolved_spokes" => 2.,
        "min_text_height" => 0.8,
        "min_text_thickness" => 0.08,
        "min_through_hole_diameter" => 0.3,
        "min_via_diameter" => 0.5,
        "use_height_for_length_calcs" => return value.as_bool() == Some(true),
        _ => return false,
    };
    value.as_f64() == Some(expected)
}

fn default_severity(edition: u8, rule: &str) -> Option<&'static str> {
    if edition == 9 {
        match rule {
            "npth_inside_courtyard" | "pth_inside_courtyard" => return Some("ignore"),
            "footprint_symbol_field_mismatch"
            | "missing_tuning_profile"
            | "track_not_centered_on_via"
            | "track_on_post_machined_layer"
            | "tuning_profile_track_geometries" => return None,
            _ => {}
        }
    }
    Some(match rule {
        "annular_width"
        | "clearance"
        | "copper_edge_clearance"
        | "courtyards_overlap"
        | "creepage"
        | "diff_pair_gap_out_of_range"
        | "diff_pair_uncoupled_length_too_long"
        | "drill_out_of_range"
        | "footprint"
        | "hole_clearance"
        | "invalid_outline"
        | "item_on_disabled_layer"
        | "items_not_allowed"
        | "length_out_of_range"
        | "malformed_courtyard"
        | "microvia_drill_out_of_range"
        | "npth_inside_courtyard"
        | "pth_inside_courtyard"
        | "shorting_items"
        | "skew_out_of_range"
        | "solder_mask_bridge"
        | "starved_thermal"
        | "text_on_edge_cuts"
        | "through_hole_pad_without_hole"
        | "too_many_vias"
        | "track_angle"
        | "track_on_post_machined_layer"
        | "track_segment_length"
        | "track_width"
        | "tracks_crossing"
        | "unconnected_items"
        | "unresolved_variable"
        | "zones_intersect" => "error",
        "connection_width"
        | "copper_sliver"
        | "duplicate_footprints"
        | "extra_footprint"
        | "footprint_symbol_field_mismatch"
        | "footprint_symbol_mismatch"
        | "hole_to_hole"
        | "holes_co_located"
        | "isolated_copper"
        | "lib_footprint_issues"
        | "lib_footprint_mismatch"
        | "mirrored_text_on_front_layer"
        | "missing_footprint"
        | "missing_tuning_profile"
        | "net_conflict"
        | "nonmirrored_text_on_back_layer"
        | "padstack"
        | "silk_edge_clearance"
        | "silk_over_copper"
        | "silk_overlap"
        | "text_height"
        | "text_thickness"
        | "track_dangling"
        | "via_dangling" => "warning",
        "footprint_filters_mismatch"
        | "footprint_type_mismatch"
        | "missing_courtyard"
        | "track_not_centered_on_via"
        | "tuning_profile_track_geometries" => "ignore",
        _ => return None,
    })
}
