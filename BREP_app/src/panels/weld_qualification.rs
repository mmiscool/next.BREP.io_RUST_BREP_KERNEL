//! Shop-authored qualification evidence and comparisons against a solved joint.
use super::{procedures::Plan, weld_inspections::{fingerprint, valid_date}};
use crate::ui_kit;
use brep_render::brep_kernel::feature_pipeline::CircumferentialGroove;
use brep_render::engine_state::{part_mass::WeldStockData, EngineState};
use eframe::egui;
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet};

const KEY: &str = "weldQualification";
const VERSION: u32 = 1;

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum JointFamily { Butt, Corner, Edge, Lap, Tee }

impl JointFamily {
    const ALL: [Self; 5] = [Self::Butt, Self::Corner, Self::Edge, Self::Lap, Self::Tee];

    fn for_feature(kind: &str) -> Option<Self> {
        match kind {
            "WELD.PLUG" | "WELD.SPOT" | "WELD.RSEAM" => Some(Self::Lap),
            "WELD.CORNER" => Some(Self::Corner),
            "WELD.EDGE" => Some(Self::Edge),
            _ => None,
        }
    }

    fn for_joint(state: &EngineState, weld: &str, kind: &str) -> Option<Self> {
        Self::for_feature(kind).or_else(|| state.circumferential_groove(weld).map(|_| Self::Butt))
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Butt => "Butt", Self::Corner => "Corner", Self::Edge => "Edge",
            Self::Lap => "Lap", Self::Tee => "Tee",
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, Ord, PartialEq, PartialOrd, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub enum WeldPosition { Flat, Horizontal, VerticalUp, VerticalDown, Overhead }

impl WeldPosition {
    const ALL: [Self; 5] = [Self::Flat, Self::Horizontal, Self::VerticalUp, Self::VerticalDown, Self::Overhead];

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Flat => "Flat",
            Self::Horizontal => "Horizontal",
            Self::VerticalUp => "Vertical up",
            Self::VerticalDown => "Vertical down",
            Self::Overhead => "Overhead",
        }
    }
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct InclinedPosition {
    pub nearest: WeldPosition,
    pub travel_inclination_deg: f64,
    /// Signed torch-entry angle from the qualification horizontal, positive when the torch enters from below.
    pub torch_rotation_deg: f64,
}

#[derive(Clone, Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct PositionReview {
    pub positions: BTreeSet<WeldPosition>,
    pub inclined: Vec<InclinedPosition>,
    pub unknown: bool,
}

impl Default for PositionReview {
    fn default() -> Self {
        Self { positions: BTreeSet::new(), inclined: Vec::new(), unknown: true }
    }
}

impl PositionReview {
    pub(super) fn label(&self) -> String {
        let mut labels = self.positions.iter().map(|position| position.label()).collect::<Vec<_>>();
        if !self.inclined.is_empty() { labels.push("Inclined"); }
        if self.unknown { labels.push("Unknown"); }
        labels.join(", ")
    }
}

#[derive(Clone, Debug, Default, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Scope {
    pub joint_families: Vec<JointFamily>,
    /// Each pair is unordered. A same-material pair lists that material twice.
    pub material_pairs: Vec<[String; 2]>,
    pub min_thickness_mm: f64,
    pub max_thickness_mm: f64,
    /// Absent when the evidence has no declared position scope.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub positions: Vec<WeldPosition>,
}

impl Scope {
    fn validate(&self) -> Result<(), String> {
        if self.joint_families.is_empty()
            || self.joint_families.iter().collect::<BTreeSet<_>>().len() != self.joint_families.len()
        {
            return Err("Select one or more distinct joint families".into());
        }
        let mut pairs = BTreeSet::new();
        if self.material_pairs.is_empty() || self.material_pairs.iter().any(|pair| {
            pair.iter().any(|part| !valid_text(part)) || !pairs.insert(material_pair(&pair[0], &pair[1]))
        }) {
            return Err("Enter one or more distinct base-material pairs".into());
        }
        if !(self.min_thickness_mm.is_finite() && self.max_thickness_mm.is_finite()
            && self.min_thickness_mm > 0.0 && self.max_thickness_mm >= self.min_thickness_mm)
        {
            return Err("Enter a positive, ordered thickness range in mm".into());
        }
        if self.positions.iter().collect::<BTreeSet<_>>().len() != self.positions.len() {
            return Err("Select distinct weld positions".into());
        }
        Ok(())
    }
}

fn valid_text(value: &str) -> bool {
    !value.is_empty() && value == value.trim() && !value.chars().any(char::is_control)
}

fn material_pair(a: &str, b: &str) -> [String; 2] {
    let mut values = [a.to_lowercase(), b.to_lowercase()];
    values.sort();
    values
}

#[derive(Clone, Debug, PartialEq, Eq, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct EvidenceKey {
    pub reference: String,
    pub revision: String,
}

impl EvidenceKey {
    pub(super) fn label(&self) -> String {
        format!("{} revision {}", self.reference, self.revision)
    }
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Record {
    pub procedure: String,
    pub evidence: EvidenceKey,
    pub reviewer: String,
    pub date: String,
    pub scope: Scope,
}

impl Record {
    fn validate(&self) -> Result<(), String> {
        if [&self.procedure, &self.evidence.reference, &self.evidence.revision, &self.reviewer]
            .iter().any(|value| !valid_text(value))
        {
            return Err("Enter the procedure revision, evidence reference and revision, and reviewer".into());
        }
        if !valid_date(&self.date) {
            return Err("Enter the evidence review date in YYYY-MM-DD form".into());
        }
        self.scope.validate()
    }

    pub(super) fn pipe_wall_refusal(&self, groove: &CircumferentialGroove) -> Option<String> {
        let [a, b] = groove.wall_thicknesses;
        let [min, max] = [self.scope.min_thickness_mm, self.scope.max_thickness_mm];
        let difference = (a - b).abs();
        (difference > max - min).then(|| format!(
            "Pipe walls {} ({a} mm) and {} ({b} mm) differ by {difference} mm. Procedure {} allows a wall difference up to {} mm across its {min}–{max} mm thickness range.",
            groove.solids[0], groove.solids[1], self.procedure, max - min,
        ))
    }
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct JointEdit {
    pub weld: String,
    /// Null clears the declaration. A feature that defines its family supplies it.
    pub family: Option<JointFamily>,
}

#[derive(Default, Deserialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct Edit {
    pub record: Option<Record>,
    pub joint: Option<JointEdit>,
}

#[derive(Debug, PartialEq, Deserialize, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct Book {
    version: u32,
    records: BTreeMap<String, Vec<Record>>,
    joint_families: BTreeMap<String, JointFamily>,
}

impl Book {
    pub(super) fn load(state: &EngineState) -> Result<Self, String> {
        let Some(value) = state.history.document_block(KEY) else {
            return Ok(Self { version: VERSION, records: BTreeMap::new(), joint_families: BTreeMap::new() });
        };
        if value["version"].as_u64() != Some(u64::from(VERSION)) {
            return Err("Unsupported weld qualification record version".into());
        }
        let book: Self = serde_json::from_value(value.clone())
            .map_err(|error| format!("Invalid weld qualification records: {error}"))?;
        for (key, revisions) in &book.records {
            let mut ids = BTreeSet::new();
            for record in revisions {
                record.validate()?;
                if &record.procedure != key || !ids.insert((&record.evidence.reference, &record.evidence.revision)) {
                    return Err(format!("Mismatched or duplicate qualification evidence for {key}"));
                }
            }
        }
        Ok(book)
    }

    pub(super) fn current(&self, procedure: Option<&str>) -> Option<&Record> {
        self.records.get(procedure?)?.last()
    }

    pub(super) fn family(&self, state: &EngineState, weld: &str, kind: &str) -> Option<JointFamily> {
        JointFamily::for_joint(state, weld, kind).or_else(|| self.joint_families.get(weld).copied())
    }
}

pub fn update(state: &mut EngineState, edit: Edit) -> Result<Book, String> {
    let mut book = Book::load(state)?;
    if edit.record.is_none() && edit.joint.is_none() {
        return Ok(book);
    }
    if let Some(reason) = state.history.locked().or_else(|| state.history.busy()) {
        return Err(reason.into());
    }
    if state.run_pending() || state.expression_preview().is_some() {
        return Err("Finish rebuilding and close any expression preview before editing weld qualification".into());
    }

    let mut changed = false;
    if let Some(record) = edit.record {
        record.validate()?;
        if !Plan::load_for_job(state)?.records.contains_key(&record.procedure) {
            return Err(format!("Unknown procedure revision {}", record.procedure));
        }
        let revisions = book.records.entry(record.procedure.clone()).or_default();
        if let Some(old) = revisions.iter().find(|old| record.evidence == old.evidence) {
            if old != &record {
                return Err(format!("{} already exists for {}. Append a new revision.",
                    record.evidence.label(), record.procedure));
            }
        } else {
            revisions.push(record);
            changed = true;
        }
    }
    if let Some(joint) = edit.joint {
        let kind = state.history.features().iter()
            .find(|f| f["inputParams"]["id"].as_str() == Some(joint.weld.as_str()))
            .and_then(|f| f["type"].as_str())
            .filter(|kind| brep_render::brep_kernel::is_weld_type(kind))
            .ok_or_else(|| format!("Unknown weld {}", joint.weld))?;
        if joint.family.is_some() && JointFamily::for_joint(state, &joint.weld, kind).is_some() {
            return Err(format!("{} already defines its joint family", joint.weld));
        }
        let old = match joint.family {
            Some(family) => book.joint_families.insert(joint.weld, family),
            None => book.joint_families.remove(&joint.weld),
        };
        changed |= old != joint.family;
    }
    if changed {
        state.history.set_document_block(KEY, Some(json!(book)), None);
        state.dirty = true;
    }
    Ok(book)
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub(super) struct Binding {
    pub(super) evidence: EvidenceKey,
    pub(super) checked_fingerprint: String,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct BaseStock {
    pub solid: String,
    pub material: Option<String>,
    pub thickness_mm: Option<f64>,
    pub thickness_source: Option<&'static str>,
}

impl BaseStock {
    pub(super) fn label(&self) -> String {
        let material = self.material.as_deref().unwrap_or("Unknown material");
        let Some(mm) = self.thickness_mm else {
            return format!("{} · {material} · unknown thickness", self.solid);
        };
        let (thickness, source) = match self.thickness_source {
            Some("sheetMetal") => (mm.to_string(), "sheet metal"),
            Some("plateFeature") => (mm.to_string(), "plate feature"),
            Some("solvedPipeWall") => (pipe_wall_label(mm), "solved pipe wall"),
            _ => (mm.to_string(), "authored stock"),
        };
        format!("{} · {material} · {thickness} mm ({source})", self.solid)
    }
}

fn pipe_wall_label(mm: f64) -> String {
    format!("{mm:.9}").trim_end_matches('0').trim_end_matches('.').to_owned()
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Finding {
    pub code: &'static str,
    pub message: String,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Assessment {
    pub joint_family: Option<JointFamily>,
    pub evidence: Option<EvidenceKey>,
    pub expected_evidence: Option<EvidenceKey>,
    pub base_stock: Vec<BaseStock>,
    /// The thinner verified wall used for a circumferential groove's thickness scope.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pipe_wall_basis_mm: Option<f64>,
    pub findings: Vec<Finding>,
    pub position: PositionReview,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub qualified_positions: Vec<WeldPosition>,
}

impl Assessment {
    pub(super) fn pipe_basis_label(&self) -> Option<String> {
        self.pipe_wall_basis_mm.map(|mm| format!("Qualification wall · {} mm (thinner wall)", pipe_wall_label(mm)))
    }

    pub(super) fn assess_position(
        &mut self, observed: PositionReview, record: Option<&Record>, binding: Option<&mut Binding>,
        uses_gravity: bool,
    ) {
        self.position = observed;
        let horizontal = if uses_gravity { "gravity horizontal" } else { "setup XY" };
        for inclined in &self.position.inclined {
            self.findings.push(finding("inclinedPosition", format!(
                "Inclined weld. Travel {:+.1}°, torch entry {:+.1}° from {horizontal}. Nearest {}.",
                inclined.travel_inclination_deg, inclined.torch_rotation_deg, inclined.nearest.label(),
            )));
        }
        let Some((record, binding)) = record.zip(binding).filter(|(record, _)| !record.scope.positions.is_empty()) else {
            return;
        };
        self.qualified_positions = record.scope.positions.clone();
        let expected = self.qualified_positions.iter().map(|position| position.label()).collect::<Vec<_>>().join(", ");
        let inclined_nearest: BTreeSet<_> = self.position.inclined.iter().map(|entry| entry.nearest).collect();
        for position in self.position.positions.union(&inclined_nearest) {
            if !self.qualified_positions.contains(position) {
                let observed = if self.position.positions.contains(position) {
                    format!("Weld position {}", position.label())
                } else {
                    format!("Inclined weld nearest to {}", position.label())
                };
                self.findings.push(finding("positionOutsideScope", format!("{observed} is outside position scope. Expected {expected}.")));
            }
        }
        if self.position.unknown {
            self.findings.push(finding("unknownWeldPosition", "Weld position is unknown where the review lacks valid poses or travel direction"));
        }
        binding.checked_fingerprint = fingerprint(json!([binding.checked_fingerprint, self.position]));
    }
}

fn finding(code: &'static str, message: impl Into<String>) -> Finding {
    Finding { code, message: message.into() }
}

pub(super) fn assess(
    family: Option<JointFamily>, record: Option<&Record>, expected: Option<&Binding>,
    pairs: &BTreeSet<[String; 2]>, participants: &[&str], stock: &BTreeMap<String, WeldStockData>,
    pipe: Option<&CircumferentialGroove>,
) -> (Assessment, Option<Binding>) {
    let bodies: BTreeSet<_> = pairs.iter().flatten().map(String::as_str)
        .chain(participants.iter().copied()).collect();
    let base_stock: Vec<_> = bodies.iter().map(|name| {
        let row = stock.get(*name);
        let pipe_thickness = pipe.and_then(|groove| {
            let index = groove.solids.iter().position(|solid| solid.as_str() == *name)?;
            Some((groove.wall_thicknesses[index], "solvedPipeWall"))
        });
        let thickness = pipe_thickness.or_else(|| row.and_then(|row| row.thickness));
        BaseStock {
            solid: (*name).into(),
            material: row.and_then(|row| row.material.clone()),
            thickness_mm: thickness.map(|(mm, _)| mm),
            thickness_source: thickness.map(|(_, source)| source),
        }
    }).collect();
    let thinner_pipe = pipe.map(|groove| {
        let index = usize::from(groove.wall_thicknesses[1] < groove.wall_thicknesses[0]);
        (&groove.solids[index], groove.wall_thicknesses[index])
    });

    let evidence = record.map(|record| record.evidence.clone());
    let expected_evidence = expected.map(|binding| binding.evidence.clone());
    let mut findings = Vec::new();
    if let Some(old) = expected_evidence.as_ref().filter(|old| Some(*old) != evidence.as_ref()) {
        let observed = evidence.as_ref().map(EvidenceKey::label).unwrap_or_else(|| "missing evidence".into());
        findings.push(finding("supersededEvidence", format!("Pinned evidence {} is superseded. Current evidence is {observed}.", old.label())));
    }
    let binding = if let Some(record) = record {
        compare_scope(&record.scope, family, pairs, &base_stock, thinner_pipe.map(|(name, _)| name.as_str()), &mut findings);
        Some(Binding {
            evidence: record.evidence.clone(),
            checked_fingerprint: fingerprint(json!([record, family, pairs, base_stock])),
        })
    } else {
        findings.push(finding("missingEvidence", "No qualification evidence for the assigned procedure revision"));
        None
    };
    (Assessment {
        joint_family: family, evidence, expected_evidence, base_stock, findings,
        pipe_wall_basis_mm: thinner_pipe.map(|(_, mm)| mm),
        position: PositionReview::default(), qualified_positions: Vec::new(),
    }, binding)
}

fn compare_scope(
    scope: &Scope, family: Option<JointFamily>, pairs: &BTreeSet<[String; 2]>,
    base_stock: &[BaseStock], thinner_pipe: Option<&str>, findings: &mut Vec<Finding>,
) {
    match family {
        None => findings.push(finding("unknownJointFamily", "Joint family is unknown. Declare the arrangement in Weld qualification.")),
        Some(observed) if !scope.joint_families.contains(&observed) => {
            let expected = scope.joint_families.iter().map(|family| family.label()).collect::<Vec<_>>().join(", ");
            findings.push(finding("jointFamilyOutsideScope", format!("Joint family {} is outside scope. Expected {expected}.", observed.label())));
        }
        _ => {}
    }
    if pairs.is_empty() {
        findings.push(finding("unknownSupportPair", "The model did not resolve an unambiguous base-part pair"));
    }

    let material_by_solid: BTreeMap<_, _> = base_stock.iter()
        .map(|stock| (stock.solid.as_str(), stock.material.as_deref())).collect();
    let allowed_materials: BTreeSet<_> = scope.material_pairs.iter().map(|p| material_pair(&p[0], &p[1])).collect();
    for [a, b] in pairs {
        if let (Some(a_material), Some(b_material)) = (
            material_by_solid[a.as_str()], material_by_solid[b.as_str()],
        ) {
            if !allowed_materials.contains(&material_pair(a_material, b_material)) {
                let expected = scope.material_pairs.iter().map(|[a, b]| format!("{a} + {b}")).collect::<Vec<_>>().join(", ");
                findings.push(finding("materialPairOutsideScope",
                    format!("{a} ({a_material}) and {b} ({b_material}) are outside material scope. Expected {expected}.")));
            }
        }
    }

    let thickness = scope.min_thickness_mm..=scope.max_thickness_mm;
    for stock in base_stock {
        let name = &stock.solid;
        if stock.material.is_none() {
            findings.push(finding("unknownBaseMaterial", format!("Base material is unknown for {name}")));
        }
        if thinner_pipe.is_some_and(|pipe| pipe != name.as_str()) { continue; }
        match stock.thickness_mm {
            None => findings.push(finding("unknownThickness", format!("Nominal stock thickness is unknown for {name}"))),
            Some(mm) if !thickness.contains(&mm) => findings.push(finding(
                "thicknessOutsideScope", format!("{name} at {mm} mm is outside the {}–{} mm scope.",
                    thickness.start(), thickness.end()))),
            _ => {}
        }
    }
}

#[derive(Clone, Default)]
struct EditorDraft {
    procedure: String,
    reference: String,
    revision: String,
    reviewer: String,
    date: String,
    scope: Scope,
    pair: [String; 2],
    weld: String,
}

pub(super) fn editor(ui: &mut egui::Ui, state: &mut EngineState, document_id: u64) {
    ui.collapsing("Weld qualification", |ui| {
        let (book, plan) = match Book::load(state).and_then(|book| {
            Ok((book, Plan::load_for_job(state)?))
        }) {
            Ok(pair) => pair,
            Err(reason) => { ui.label(reason); return; }
        };
        let id = ui.id().with(("weld-qualification-draft", document_id));
        let mut draft = ui.ctx().data_mut(|data| data.get_temp::<EditorDraft>(id)).unwrap_or_default();
        egui::ComboBox::from_label("Procedure revision")
            .selected_text(if draft.procedure.is_empty() { "Select revision" } else { &draft.procedure })
            .show_ui(ui, |ui| {
                for procedure in plan.records.keys() {
                    ui.selectable_value(&mut draft.procedure, procedure.clone(), procedure);
                }
            });
        if let Some(revisions) = book.records.get(&draft.procedure) {
            for (i, record) in revisions.iter().enumerate() {
                let status = if i + 1 == revisions.len() { "Current" } else { "Superseded" };
                ui.collapsing(format!("{status} · {}", record.evidence.label()), |ui| {
                    ui.label(format!("{} · {}", record.reviewer, record.date));
                    ui.label(record.scope.joint_families.iter().map(|family| family.label()).collect::<Vec<_>>().join(", "));
                    for [a, b] in &record.scope.material_pairs {
                        ui.label(format!("{a} + {b}"));
                    }
                    ui.label(format!("{}–{} mm stock", record.scope.min_thickness_mm, record.scope.max_thickness_mm));
                    if !record.scope.positions.is_empty() {
                        ui.label(record.scope.positions.iter().map(|position| position.label()).collect::<Vec<_>>().join(", "));
                    }
                });
            }
        }

        let mut edit = Edit::default();
        ui.collapsing("Append evidence revision", |ui| {
            for (label, value) in [
                ("Evidence reference", &mut draft.reference), ("Evidence revision", &mut draft.revision),
                ("Reviewer", &mut draft.reviewer), ("Date (YYYY-MM-DD)", &mut draft.date),
            ] {
                ui.horizontal(|ui| { ui.label(label); ui.text_edit_singleline(value); });
            }
            ui.label("Joint families");
            ui.horizontal_wrapped(|ui| {
                for family in JointFamily::ALL {
                    let approved = draft.scope.joint_families.contains(&family);
                    if ui.selectable_label(approved, family.label()).clicked() {
                        if approved {
                            draft.scope.joint_families.retain(|item| *item != family);
                        } else {
                            draft.scope.joint_families.push(family);
                        }
                    }
                }
            });
            ui.label("Qualified positions (optional)");
            ui.horizontal_wrapped(|ui| {
                for position in WeldPosition::ALL {
                    let approved = draft.scope.positions.contains(&position);
                    if ui.selectable_label(approved, position.label()).clicked() {
                        if approved {
                            draft.scope.positions.retain(|item| *item != position);
                        } else {
                            draft.scope.positions.push(position);
                        }
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("Stock thickness (mm)");
                ui.add(egui::DragValue::new(&mut draft.scope.min_thickness_mm).prefix("Min ").speed(0.1));
                ui.add(egui::DragValue::new(&mut draft.scope.max_thickness_mm).prefix("Max ").speed(0.1));
            });
            let mut remove = None;
            for (i, pair) in draft.scope.material_pairs.iter().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("{} + {}", pair[0], pair[1]));
                    if ui.add(ui_kit::Button::new("Remove")).clicked() {
                        remove = Some(i);
                    }
                });
            }
            if let Some(i) = remove {
                draft.scope.material_pairs.remove(i);
            }
            ui.label("Base-material pair");
            ui.horizontal(|ui| {
                for name in &mut draft.pair {
                    ui.add(egui::TextEdit::singleline(name).desired_width(86.0));
                }
                if ui.add(ui_kit::Button::new("Add pair")).clicked() {
                    draft.scope.material_pairs.push(draft.pair.each_ref().map(|name| name.trim().into()));
                    draft.pair = Default::default();
                }
            });
            if ui.add(ui_kit::Button::new("Save evidence revision")).clicked() {
                edit.record = Some(Record {
                    procedure: draft.procedure.clone(),
                    evidence: EvidenceKey { reference: draft.reference.trim().into(), revision: draft.revision.trim().into() },
                    reviewer: draft.reviewer.trim().into(), date: draft.date.trim().into(), scope: draft.scope.clone(),
                });
            }
        });

        ui.collapsing("Declare joint family", |ui| {
            let welds: BTreeMap<_, _> = state.history.features().iter().filter_map(|f| {
                let kind = f["type"].as_str().filter(|kind| brep_render::brep_kernel::is_weld_type(kind))?;
                Some((f["inputParams"]["id"].as_str()?, kind))
            }).collect();
            egui::ComboBox::from_label("Weld")
                .selected_text(if draft.weld.is_empty() { "Select weld" } else { &draft.weld })
                .show_ui(ui, |ui| {
                    for id in welds.keys() {
                        ui.selectable_value(&mut draft.weld, (*id).into(), *id);
                    }
                });
            if let Some(kind) = welds.get(draft.weld.as_str()) {
                let mut family = book.family(state, &draft.weld, kind);
                if JointFamily::for_joint(state, &draft.weld, kind).is_some() {
                    if let Some(family) = family {
                        ui.label(format!("Feature defines {}", family.label()));
                    }
                } else {
                    let previous = family;
                    egui::ComboBox::from_label("Joint family")
                        .selected_text(family.map(JointFamily::label).unwrap_or("Unknown"))
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut family, None, "Unknown");
                            for choice in JointFamily::ALL {
                                ui.selectable_value(&mut family, Some(choice), choice.label());
                            }
                        });
                    if family != previous {
                        edit.joint = Some(JointEdit { weld: draft.weld.clone(), family });
                    }
                }
            }
        });
        if edit.record.is_some() || edit.joint.is_some() {
            if let Err(reason) = update(state, edit) {
                state.push_notice(reason);
            }
        }
        ui.ctx().data_mut(|data| data.insert_temp(id, draft));
    });
}
