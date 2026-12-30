//! A family seed's table (`.fbrep`): one row per member, and the
//! Generate that writes each row out as an ordinary `.nbrep` part next
//! to the family file.
//!
//! The table lives in the family document itself, as the top-level
//! `familyTable` block. The history keeps unknown top-level keys verbatim
//! (it holds the document as a JSON value), so the block rides save, open and
//! every undo snapshot with no engine support beyond a setter.
//!
//! A row's values are EXPRESSION SOURCE, keyed by the expression name a
//! column drives: Generate replaces that name's definition in the member's
//! `expressions` source with the row's text. The history's `configurator`
//! object was the other candidate and does not fit: it carries numbers only
//! (a row may say `m * 2`), it reaches the model only where the author wrote
//! `configurator.x` in every expression, and it has no editor.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

// The table, its rows and the pure functions over them (the rewrite, the
// effective row, the fingerprints) are the kernel's, shared with the PLM server
// (I2, 2026-11-01): one copy, so a member and a stamp the server writes are
// the ones this app writes.
pub use brep_render::brep_kernel::family::{
    effective_row, history_hash, rewrite_expressions, row_hash, FamilyColumn, FamilyRow, FamilyTable,
    FAMILY_SOURCE_KEY, FAMILY_TABLE_KEY,
};

/// The table a document carries, or an empty one when it has none (or the
/// document does not parse). An error, the sentence for the user, for a table
/// that cannot be read.
pub fn read_table(history_json: &str) -> Result<FamilyTable, String> {
    let document: serde_json::Value = serde_json::from_str(history_json).unwrap_or_default();
    match document.get(FAMILY_TABLE_KEY) {
        None | Some(serde_json::Value::Null) => Ok(FamilyTable::default()),
        Some(block) => serde_json::from_value(block.clone()).map_err(|_| brep_render::unreadable::sentence(FAMILY_TABLE_KEY)),
    }
}

/// `history_json` with its table replaced by `table`. Every other field is
/// kept as it was.
pub fn write_table(history_json: &str, table: &FamilyTable) -> Result<String, String> {
    let mut document: serde_json::Value =
        serde_json::from_str(history_json).map_err(|e| format!("family document: {e}"))?;
    let object = document
        .as_object_mut()
        .ok_or("family document: not a JSON object")?;
    let block = serde_json::to_value(table).map_err(|e| format!("family table: {e}"))?;
    object.insert(FAMILY_TABLE_KEY.into(), block);
    Ok(document.to_string())
}

/// The table the engine's document carries (empty when it has none). The
/// cheap read for a panel: no serialization of the whole document.
pub fn engine_table(engine: &brep_render::engine_state::EngineState) -> FamilyTable {
    engine
        .history
        .document_block(FAMILY_TABLE_KEY)
        .and_then(|block| serde_json::from_value(block.clone()).ok())
        .unwrap_or_default()
}

/// Replace the engine document's table as a USER edit: one undo step, the
/// dirty dot lit. `coalesce` groups a typing run into one step (pass the same
/// key for every keystroke into one cell, e.g. `cell:3:length`); `None` is a
/// step of its own (add or remove a row or a column).
///
/// The targeted twin of [`write_table`]: it touches the one block instead of
/// re-parsing the whole document.
pub fn apply_table(
    engine: &mut brep_render::engine_state::EngineState,
    table: &FamilyTable,
    coalesce: Option<&str>,
) {
    let block = serde_json::to_value(table).unwrap_or(serde_json::Value::Null);
    engine
        .history
        .set_document_block(FAMILY_TABLE_KEY, Some(block), coalesce);
}

/// The member's `expressions` source, exactly as Generate bakes it: every
/// statement that defines a name the row sets becomes `name = <row text>`,
/// in place, so later statements that use it see the row's value. A name the
/// source never defines is added at the end. Comments outside the replaced
/// statements are kept; the rest of the source is untouched byte for byte.
///
/// Pass the row through [`effective_row`] first, as Generate does.
pub fn member_expressions(expressions: &str, row: &FamilyRow) -> String {
    rewrite_expressions(expressions, &row.values)
}

/// Why `part_number` cannot be a file name, if it cannot.
pub fn part_number_problem(part_number: &str) -> Option<String> {
    let name = part_number.trim();
    if name.is_empty() {
        return Some("no part number".into());
    }
    if name == "." || name == ".." {
        return Some(format!("'{name}' is not a file name"));
    }
    if let Some(bad) = name
        .chars()
        .find(|c| matches!(c, '/' | '\\' | '<' | '>' | ':' | '"' | '|' | '?' | '*') || c.is_control())
    {
        return Some(format!("'{name}' is not a valid file name (it contains '{bad}')"));
    }
    // Windows reserves these device names with or without an extension, in
    // any case; files move between machines, so they are refused everywhere.
    let stem = name.split('.').next().unwrap_or(name).trim_end().to_ascii_uppercase();
    let reserved = matches!(stem.as_str(), "CON" | "PRN" | "AUX" | "NUL")
        || ((stem.starts_with("COM") || stem.starts_with("LPT"))
            && stem.len() == 4
            && matches!(stem.as_bytes()[3], b'1'..=b'9'));
    if reserved {
        return Some(format!("'{name}' is a reserved device name on Windows"));
    }
    match crate::document_class::DocumentClass::of_name(name) {
        Some(class) if class != crate::document_class::DocumentClass::Normal => Some(format!(
            "'{name}' names a {} file, and a member is a normal part",
            class.label().to_ascii_lowercase()
        )),
        _ => None,
    }
}

/// The store identity of `part_number`'s member: `<part number>.nbrep` in the
/// family file's own folder. A path on native, a `/models/...` path in the
/// browser, a bare file name for a family known only by a bare name (which
/// both stores resolve into their models folder). `None` when the family has
/// never been saved (there is no folder to be beside) or the part number
/// cannot be a file name ([`part_number_problem`]).
pub fn member_identity(family_identity: Option<&str>, part_number: &str) -> Option<String> {
    let family = family_identity?;
    if part_number_problem(part_number).is_some() {
        return None;
    }
    let stem = crate::document_class::strip_class_extension(part_number.trim());
    Some(crate::store::sibling_identity(
        family,
        &crate::document_class::DocumentClass::Normal.file_name(stem),
    ))
}

/// What produced a family member — stamped into the member document by
/// Generate, and compared by the next Generate to skip an unchanged row.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FamilySource {
    /// The family's file name (`bolt.fbrep`). Members sit beside their family,
    /// so the name is enough to find it again, and it survives the folder
    /// being moved or copied.
    pub family: String,
    /// The row's part number (the member's own file stem).
    pub part_number: String,
    /// [`row_hash`] of the row that produced the member.
    pub values_hash: String,
    /// [`history_hash`] of the family at generation.
    pub history_hash: String,
}

/// The family stamp a document carries, if it is a family member.
pub fn family_source(document: &serde_json::Value) -> Option<FamilySource> {
    document
        .get(FAMILY_SOURCE_KEY)
        .and_then(|block| serde_json::from_value(block.clone()).ok())
}

/// The family stamp of the document the engine holds.
pub fn engine_family_source(engine: &brep_render::engine_state::EngineState) -> Option<FamilySource> {
    engine
        .history
        .document_block(FAMILY_SOURCE_KEY)
        .and_then(|block| serde_json::from_value(block.clone()).ok())
}

/// What Generate did, one entry per table row, in table order.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct GenerateReport {
    pub rows: Vec<RowOutcome>,
}

#[derive(Debug, Clone, PartialEq)]
pub enum RowOutcome {
    Written { part_number: String },
    Skipped { part_number: String, reason: String },
    Failed { part_number: String, reason: String },
}

impl RowOutcome {
    pub fn part_number(&self) -> &str {
        match self {
            Self::Written { part_number }
            | Self::Skipped { part_number, .. }
            | Self::Failed { part_number, .. } => part_number,
        }
    }

    /// `written` / `skipped` / `failed`.
    pub fn status(&self) -> &'static str {
        match self {
            Self::Written { .. } => "written",
            Self::Skipped { .. } => "skipped",
            Self::Failed { .. } => "failed",
        }
    }

    /// The reason, for a skipped or failed row.
    pub fn reason(&self) -> Option<&str> {
        match self {
            Self::Written { .. } => None,
            Self::Skipped { reason, .. } | Self::Failed { reason, .. } => Some(reason),
        }
    }
}

impl GenerateReport {
    /// The report as JSON, for the automation blob and the log.
    pub fn to_json(&self) -> serde_json::Value {
        serde_json::Value::Array(
            self.rows
                .iter()
                .map(|row| {
                    serde_json::json!({
                        "partNumber": row.part_number(),
                        "status": row.status(),
                        "reason": row.reason(),
                    })
                })
                .collect(),
        )
    }

    /// One line: how many rows were written, skipped and failed.
    pub fn summary(&self) -> String {
        let count = |status: &str| self.rows.iter().filter(|row| row.status() == status).count();
        format!(
            "{} written, {} unchanged, {} failed",
            count("written"),
            count("skipped"),
            count("failed")
        )
    }
}

/// The member document for `row` (already an [`effective_row`]): the family's
/// model with the row's values baked into its expressions, the table and the
/// class dropped (a member is a normal part), the row's part number and
/// description in its part attributes, and the family stamp.
pub fn member_document(
    family: &serde_json::Value,
    family_file: &str,
    row: &FamilyRow,
) -> serde_json::Value {
    let expressions = family
        .get("expressions")
        .and_then(serde_json::Value::as_str)
        .unwrap_or_default();
    let mut member = family.clone();
    if let Some(object) = member.as_object_mut() {
        object.remove(FAMILY_TABLE_KEY);
        object.remove(crate::document_class::DOCUMENT_CLASS_KEY);
        object.remove(crate::template::TEMPLATE_INPUTS_KEY);
        object.remove(crate::template::TEMPLATE_SOURCE_KEY);
        // A member's lineage is its family stamp; a chain the family document
        // inherited from a Save As would make every member a relative of
        // whatever the family was copied from.
        object.remove(brep_render::engine_state::replace_component::DERIVED_FROM_KEY);
        object.insert(
            "expressions".into(),
            serde_json::Value::String(member_expressions(expressions, row)),
        );
        let attributes = object
            .entry(brep_render::engine_state::PART_ATTRIBUTES)
            .or_insert_with(|| serde_json::json!({}));
        if !attributes.is_object() {
            *attributes = serde_json::json!({});
        }
        attributes["Part_Number"] = serde_json::Value::String(row.part_number.trim().into());
        if !row.description.trim().is_empty() {
            attributes["Description"] = serde_json::Value::String(row.description.trim().into());
        }
        let stamp = FamilySource {
            family: family_file.to_string(),
            part_number: row.part_number.trim().to_string(),
            values_hash: row_hash(row),
            history_hash: history_hash(family),
        };
        object.insert(
            FAMILY_SOURCE_KEY.into(),
            serde_json::to_value(stamp).unwrap_or(serde_json::Value::Null),
        );
    }
    // A row that changes a count a range point reads (a lead count) gives the
    // member other points: its pins follow them, as they do when the count is
    // typed in the family itself. A row whose range cannot be read keeps the
    // family's pins; the member's pin report says what does not pair.
    let _ = brep_render::brep_kernel::follow_expression_edit(family, &mut member);
    member
}

/// Why a row's model does not evaluate, if it does not: the member's
/// expressions must build, and every value the row sets must come out a
/// finite number. The geometry is NOT run here — a row that only breaks a
/// feature is written, and shows its feature error when opened.
pub fn row_evaluation_problem(family: &serde_json::Value, row: &FamilyRow) -> Option<String> {
    let expressions = family
        .get("expressions")
        .and_then(serde_json::Value::as_str)
        .unwrap_or_default();
    let configurator = family.get("configurator").cloned().unwrap_or(serde_json::Value::Null);
    let source = member_expressions(expressions, row);
    let env = match brep_render::brep_kernel::Env::build(&source, &configurator) {
        Ok(env) => env,
        Err(error) => {
            let set: Vec<String> =
                row.values.iter().map(|(name, value)| format!("{name} = {}", value.trim())).collect();
            return Some(format!("with {} the expressions do not evaluate: {error}", set.join(", ")));
        }
    };
    for name in row.values.keys() {
        match env.eval(name) {
            Ok(value) if value.is_finite() => {}
            Ok(value) => return Some(format!("{name} evaluates to {value}")),
            Err(error) => return Some(format!("{name} does not evaluate: {error}")),
        }
    }
    None
}

/// Generate every row of the family `family_json` as `<part number>.nbrep`
/// beside the family file `family_identity` (its store identity: a path on
/// native, a `/models/...` path in the browser; `None` for a family that has
/// never been saved, which has nowhere to write beside).
///
/// Every row is tried; one that cannot be written is reported and the rest
/// still generate. A row is SKIPPED when its member file already carries this
/// family's stamp with the same row hash and the same history hash — so an
/// unchanged row is not rewritten, and every row is rewritten after the
/// family's model changes. A member file that exists without that stamp (made
/// by hand, or by another family) is overwritten: that is the spec's rule.
/// Nothing here deletes anything: a row removed from the table leaves its
/// member where it is.
pub fn generate_family(
    store: &dyn crate::store::ModelStore,
    family_identity: Option<&str>,
    family_json: &str,
) -> GenerateReport {
    let table = match read_table(family_json) {
        Ok(table) => table,
        Err(reason) => return GenerateReport { rows: vec![RowOutcome::Failed { part_number: String::new(), reason }] },
    };
    let fail_all = |reason: &str| GenerateReport {
        rows: table
            .rows
            .iter()
            .map(|row| RowOutcome::Failed {
                part_number: row.part_number.clone(),
                reason: reason.to_string(),
            })
            .collect(),
    };
    let Some(identity) = family_identity else {
        return fail_all("save the family first: members are written beside the family file");
    };
    let family: serde_json::Value = match serde_json::from_str(family_json) {
        Ok(value) => value,
        Err(error) => return fail_all(&format!("the family document does not parse: {error}")),
    };
    let family_file = crate::store::file_name_of(identity);
    let history = history_hash(&family);
    let mut seen: BTreeMap<String, usize> = BTreeMap::new();
    let mut report = GenerateReport::default();
    for (index, raw) in table.rows.iter().enumerate() {
        let part_number = raw.part_number.clone();
        let fail = |reason: String| RowOutcome::Failed { part_number: part_number.clone(), reason };
        if let Some(problem) = part_number_problem(&part_number) {
            report.rows.push(fail(problem));
            continue;
        }
        // Case-insensitive: two rows that differ only in case are one file on
        // Windows and macOS, and the second would silently replace the first.
        let key = crate::document_class::strip_class_extension(part_number.trim()).to_lowercase();
        if let Some(first) = seen.get(&key) {
            report.rows.push(fail(format!("the same part number as row {}", first + 1)));
            continue;
        }
        seen.insert(key, index);
        let row = effective_row(&table, raw);
        if let Some(problem) = row_evaluation_problem(&family, &row) {
            report.rows.push(fail(problem));
            continue;
        }
        let Some(member_id) = member_identity(Some(identity), &part_number) else {
            report.rows.push(fail("no file name for this row".into()));
            continue;
        };
        let values = row_hash(&row);
        let unchanged = store
            .read(&member_id)
            .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok())
            .and_then(|document| family_source(&document))
            .is_some_and(|stamp| {
                stamp.family == family_file
                    && stamp.values_hash == values
                    && stamp.history_hash == history
            });
        if unchanged {
            report.rows.push(RowOutcome::Skipped {
                part_number,
                reason: "unchanged since it was last generated".into(),
            });
            continue;
        }
        let member = member_document(&family, &family_file, &row);
        match store.write(&member_id, &member.to_string()) {
            Ok(()) => report.rows.push(RowOutcome::Written { part_number }),
            Err(error) => report.rows.push(fail(error)),
        }
    }
    report
}

