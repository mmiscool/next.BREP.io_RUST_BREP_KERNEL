//! Quantities derived from the pinned, solved motions of a saved weld job.
use super::{Binding, GroovePass, InputStamp, JobStatus, Row, cam_document, input_stamp, load, multi, resolve, weld_label};
use crate::document::cam::CamDocument;
use crate::panels::file::{SaveBody, SaveRequest};
use crate::panels::procedures::{Plan, Procedure};
use brep_render::engine_state::{EngineState, csv_field};
use eframe::egui;
use serde::Serialize;
use std::collections::{BTreeMap, HashMap};

pub(super) const NOTICE: &str = "Planned arc and process-off travel only. Refixture time, machine cycles, gas preflow and postflow are excluded.";

pub(super) struct SavedReview {
    pub(super) bindings: Vec<(String, Binding)>,
    pub(super) live: BTreeMap<String, Row>,
    pub(super) current: bool,
    pub(super) notes: Vec<String>,
    rate: Option<f64>,
}

impl SavedReview {
    pub(super) fn new(
        bindings: Vec<(String, Binding)>,
        rate: Option<f64>,
        observed: Result<(JobStatus, Vec<String>, Vec<Row>), String>,
    ) -> Self {
        let current = observed
            .as_ref()
            .is_ok_and(|(status, _, _)| *status == JobStatus::Current);
        let (notes, rows) = observed
            .map(|(_, notes, rows)| (notes, rows))
            .unwrap_or_else(|reason| (vec![reason], Vec::new()));
        let live = rows
            .into_iter()
            .map(|row| (row.weld.clone(), row))
            .collect();
        Self {
            bindings,
            live,
            current,
            notes,
            rate,
        }
    }
}

pub(super) fn saved_review(
    state: &EngineState,
    doc: &CamDocument,
    id: &str,
) -> Result<SavedReview, String> {
    if doc.multi_setup_weld_jobs.contains_key(id) {
        return multi::saved_review(state, doc, id);
    }
    saved_single_review(state, doc, id)
}

pub(super) fn saved_single_review(
    state: &EngineState,
    doc: &CamDocument,
    id: &str,
) -> Result<SavedReview, String> {
    let job = load(doc, id)?.ok_or_else(|| format!("No saved assembly weld job for {id}"))?;
    let bindings = job
        .bindings
        .into_iter()
        .map(|binding| (id.to_owned(), binding))
        .collect();
    let observed = resolve(state, doc, id, None).map(|review| {
        let packet = review.packet;
        let mut notes = packet.issues;
        if !packet.unchecked_parts.is_empty() {
            notes.push(format!(
                "Transfer screening unavailable for {}",
                packet.unchecked_parts.join(", ")
            ));
        }
        (packet.status, notes, packet.rows)
    });
    Ok(SavedReview::new(
        bindings,
        job.settings.transfer_rate_mm_min,
        observed,
    ))
}

pub(super) fn validate_transfer_rate(rate: Option<f64>) -> Result<(), String> {
    if rate.is_some_and(|rate| !rate.is_finite() || rate <= 0.0) {
        return Err("Transfer rate (mm/min) must be positive when supplied".into());
    }
    Ok(())
}

pub(super) fn edit_transfer_rate(ui: &mut egui::Ui, rate: &mut Option<f64>) {
    ui.horizontal(|ui| {
        let mut value = rate.unwrap_or_default();
        ui.label("Transfer rate (mm/min, 0 clears)");
        if ui
            .add(
                egui::DragValue::new(&mut value)
                    .range(0.0..=f64::MAX)
                    .speed(1.0),
            )
            .changed()
        {
            *rate = (value > 0.0).then_some(value);
        }
    });
}

#[derive(Default, Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct Amounts {
    arc_s: Option<f64>,
    transfer_s: Option<f64>,
    deposited_volume_mm3: Option<f64>,
    deposited_mass_kg: Option<f64>,
    wire_length_m: Option<f64>,
    wire_mass_kg: Option<f64>,
    shielding_gas_l: Option<f64>,
    deposition_efficiency: Option<f64>,
}

type Measure = (&'static str, fn(&Amounts) -> Option<f64>);

const MEASURES: [Measure; 8] = [
    ("Arc time (s)", |a| a.arc_s),
    ("Process-off transfer time (s)", |a| a.transfer_s),
    ("Deposited volume (mm3)", |a| a.deposited_volume_mm3),
    ("Deposited mass (kg)", |a| a.deposited_mass_kg),
    ("Wire length (m)", |a| a.wire_length_m),
    ("Wire mass (kg)", |a| a.wire_mass_kg),
    ("Shielding gas (L)", |a| a.shielding_gas_l),
    ("Deposition efficiency (ratio)", |a| a.deposition_efficiency),
];

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct Density {
    value_g_cm3: f64,
    source: String,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
struct EstimateRow {
    weld: String,
    setup: String,
    procedure: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    tack_for: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    groove_pass: Option<GroovePass>,
    amounts: Amounts,
    density: Option<Density>,
    findings: Vec<String>,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
struct Subtotal {
    amounts: Amounts,
    findings: Vec<String>,
}

#[derive(Debug, Default, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
struct PhaseTotals {
    tack: Subtotal,
    deposition: Subtotal,
}

#[derive(Debug, Serialize)]
#[cfg_attr(feature = "automation", derive(schemars::JsonSchema))]
#[serde(rename_all = "camelCase")]
pub struct Estimate {
    job: String,
    current: bool,
    notice: &'static str,
    rows: Vec<EstimateRow>,
    totals: Amounts,
    #[serde(skip_serializing_if = "Option::is_none")]
    phase_totals: Option<PhaseTotals>,
    findings: Vec<String>,
}

fn transfer_seconds(row: &Row, rate: Option<f64>, findings: &mut Vec<String>) -> Option<f64> {
    if let Some(reindex) = &row.parked_reindex {
        findings.push(format!("Transfer time from {} requires the parked reindex in Machine qualification", reindex.from_weld));
        return None;
    }
    let distance = row.joint_air_mm? + row.incoming.as_ref().map_or(0.0, |link| link.distance_mm);
    if distance == 0.0 {
        return Some(0.0);
    }
    let Some(rate) = rate else {
        findings.push("Missing job transfer rate (mm/min)".into());
        return None;
    };
    Some(distance / rate * 60.0)
}

fn common_density(state: &EngineState, row: &Row, findings: &mut Vec<String>) -> Option<Density> {
    let mut values = Vec::new();
    let mut missing = Vec::new();
    for stock in &row.qualification.base_stock {
        match state.solid_density(&stock.solid) {
            Some((value, _)) => values.push((stock.solid.as_str(), value)),
            None => missing.push(stock.solid.as_str()),
        }
    }
    if !missing.is_empty() {
        findings.push(format!("Missing base density for {}", missing.join(", ")));
    }
    let Some((_, first)) = values.first().copied() else {
        if missing.is_empty() {
            findings.push("Missing base solids for deposited mass".into());
        }
        return None;
    };
    if values.iter().any(|(_, value)| *value != first) {
        let names = values
            .iter()
            .map(|(name, density)| format!("{name} ({density} g/cm³)"))
            .collect::<Vec<_>>()
            .join(", ");
        findings.push(format!("Base densities differ for {names}"));
        return None;
    }
    missing.is_empty().then(|| Density {
        value_g_cm3: first,
        source: format!(
            "Common base density · {}",
            values
                .iter()
                .map(|(name, _)| *name)
                .collect::<Vec<_>>()
                .join(", ")
        ),
    })
}

fn supplied(
    value: Option<f64>,
    name: &str,
    procedure: &str,
    findings: &mut Vec<String>,
) -> Option<f64> {
    if value.is_none() {
        findings.push(format!("{procedure}: missing {name}"));
    }
    value
}

fn finite(value: f64, quantity: &str, findings: &mut Vec<String>) -> Option<f64> {
    if value.is_finite() {
        return Some(value);
    }
    findings.push(format!("{quantity} is outside the supported range"));
    None
}

fn efficiency(
    deposited: Option<f64>,
    wire: Option<f64>,
    findings: &mut Vec<String>,
) -> Option<f64> {
    let wire = wire?;
    if wire <= 0.0 {
        findings.push("Deposition efficiency requires nonzero wire mass".into());
        return None;
    }
    let ratio = finite(deposited? / wire, "Deposition efficiency", findings)?;
    findings.extend(efficiency_advisory(ratio));
    Some(ratio)
}

fn efficiency_advisory(ratio: f64) -> Option<String> {
    (!(0.5..=1.0).contains(&ratio)).then(|| format!(
        "Deposition efficiency advisory · {:.1}% is outside 50–100%",
        100.0 * ratio
    ))
}

impl Estimate {
    pub(super) fn efficiency_advisories(&self) -> impl Iterator<Item = (&str, String)> {
        self.rows.iter().filter_map(|row| {
            Some((row.weld.as_str(), efficiency_advisory(row.amounts.deposition_efficiency?)?))
        })
    }
}

fn estimate_row(
    state: &EngineState,
    row: &Row,
    procedure: &Procedure,
    key: &str,
    volume: Option<Result<f64, String>>,
    rate: Option<f64>,
    result: &mut EstimateRow,
) {
    let findings = &mut result.findings;
    let arc_s = row
        .deposited_mm
        .zip(row.speed_mm_sec)
        .and_then(|(length, speed)| finite(length / speed, "Arc time", findings));
    let transfer_s = transfer_seconds(row, rate, findings)
        .and_then(|time| finite(time, "Process-off transfer time", findings));
    let deposited_volume_mm3 = match volume {
        Some(Ok(volume)) => Some(volume),
        Some(Err(reason)) => {
            findings.push(reason);
            None
        }
        None => {
            findings.push("Missing deposited bead measurement".into());
            None
        }
    };
    let filler_density = supplied(
        procedure.density_g_cm3,
        "filler density (g/cm³)",
        key,
        findings,
    );
    result.density = filler_density
        .map(|value_g_cm3| Density {
            value_g_cm3,
            source: format!("Procedure filler density · {key}"),
        })
        .or_else(|| common_density(state, row, findings));
    let deposited_mass_kg =
        deposited_volume_mm3
            .zip(result.density.as_ref())
            .and_then(|(volume, density)| {
                finite(
                    volume * (density.value_g_cm3 * 1e-6),
                    "Deposited mass",
                    findings,
                )
            });
    let feed = supplied(
        procedure.wire_feed_m_min,
        "wire feed (m/min)",
        key,
        findings,
    );
    let diameter = supplied(
        procedure.wire_diameter_mm,
        "wire diameter (mm)",
        key,
        findings,
    );
    let gas = supplied(
        procedure.shielding_gas_l_min,
        "shielding gas flow (L/min)",
        key,
        findings,
    );
    let arc_minutes = arc_s.map(|value| value / 60.0);
    let wire_length_m = arc_minutes
        .zip(feed)
        .and_then(|(minutes, feed)| finite(minutes * feed, "Wire length", findings));
    let wire_mass_kg = wire_length_m.zip(diameter).zip(filler_density).and_then(
        |((length, diameter), density)| {
            let section = std::f64::consts::PI * (diameter * 0.5).powi(2);
            finite(length * section * (density * 1e-3), "Wire mass", findings)
        },
    );
    let shielding_gas_l = arc_minutes
        .zip(gas)
        .and_then(|(minutes, flow)| finite(minutes * flow, "Shielding gas volume", findings));
    let deposition_efficiency = efficiency(deposited_mass_kg, wire_mass_kg, findings);
    result.amounts = Amounts {
        arc_s,
        transfer_s,
        deposited_volume_mm3,
        deposited_mass_kg,
        wire_length_m,
        wire_mass_kg,
        shielding_gas_l,
        deposition_efficiency,
    };
}

pub(super) fn calculate(
    state: &EngineState,
    job: &str,
    review: &SavedReview,
) -> Result<Estimate, String> {
    let mut volumes = BTreeMap::new();
    let plan = if review.current {
        let bindings = review.bindings.iter().map(|(_, binding)| binding);
        volumes = state.measure_weld_deposits(bindings.clone()
            .filter(|binding| binding.groove_pass.is_none()).map(|binding| &binding.weld));
        volumes.extend(state.measure_groove_opening_deposits(bindings
            .filter_map(|binding| {
                binding.groove_pass.as_ref().map(|pass| (pass.feature.as_str(), binding.weld.as_str()))
            })));
        Some(Plan::load_for_job(state)?)
    } else {
        None
    };
    let mut rows = Vec::new();
    for (setup, binding) in &review.bindings {
        let mut result = EstimateRow {
            weld: binding.weld.clone(),
            setup: setup.clone(),
            procedure: binding.procedure.clone(),
            tack_for: binding.tack_for.clone(),
            groove_pass: binding.groove_pass.clone(),
            amounts: Amounts::default(),
            density: None,
            findings: Vec::new(),
        };
        let live = review.live.get(&binding.weld);
        match (
            live,
            plan.as_ref()
                .and_then(|plan| plan.records.get(&binding.procedure)),
        ) {
            (Some(row), Some(procedure)) => estimate_row(
                state,
                row,
                procedure,
                &binding.procedure,
                volumes.remove(&binding.weld),
                review.rate,
                &mut result,
            ),
            _ if review.current => result
                .findings
                .push("Missing saved weld review or procedure revision".into()),
            _ => {
                result
                    .findings
                    .push("Review and save the stale weld job to estimate quantities".into());
                if let Some(reason) = live.and_then(|row| row.reason.as_ref()) {
                    result.findings.push(reason.clone());
                }
            }
        }
        rows.push(result);
    }
    let mut findings = if review.current {
        Vec::new()
    } else {
        review.notes.clone()
    };
    let mut phase_totals = rows.iter().any(|row| row.tack_for.is_some()).then(PhaseTotals::default);
    let totals = if review.current {
        if let Some(phases) = &mut phase_totals {
            let (tacks, deposits): (Vec<_>, Vec<_>) = rows.iter().partition(|row| row.tack_for.is_some());
            phases.tack.amounts = sum_amounts(&tacks, &mut phases.tack.findings);
            phases.deposition.amounts = sum_amounts(&deposits, &mut phases.deposition.findings);
        }
        sum_amounts(&rows.iter().collect::<Vec<_>>(), &mut findings)
    } else {
        Amounts::default()
    };
    Ok(Estimate {
        job: job.into(),
        current: review.current,
        notice: NOTICE,
        rows,
        totals,
        phase_totals,
        findings,
    })
}

fn sum_amounts(rows: &[&EstimateRow], findings: &mut Vec<String>) -> Amounts {
    let mut sum = |(quantity, measure): Measure| {
        let missing: Vec<_> = rows
            .iter()
            .filter(|row| measure(&row.amounts).is_none())
            .map(|row| row.weld.as_str())
            .collect();
        if !missing.is_empty() {
            findings.push(format!("{quantity} unavailable for {}", missing.join(", ")));
            return None;
        }
        finite(
            rows.iter().filter_map(|row| measure(&row.amounts)).sum(),
            quantity,
            findings,
        )
    };
    let mut totals = Amounts {
        arc_s: sum(MEASURES[0]),
        transfer_s: sum(MEASURES[1]),
        deposited_volume_mm3: sum(MEASURES[2]),
        deposited_mass_kg: sum(MEASURES[3]),
        wire_length_m: sum(MEASURES[4]),
        wire_mass_kg: sum(MEASURES[5]),
        shielding_gas_l: sum(MEASURES[6]),
        deposition_efficiency: None,
    };
    totals.deposition_efficiency =
        efficiency(totals.deposited_mass_kg, totals.wire_mass_kg, findings);
    totals
}

pub fn read_estimate(state: &EngineState, job: &str) -> Result<Estimate, String> {
    let review = saved_review(state, &cam_document(state)?, job)?;
    calculate(state, job, &review)
}

pub fn estimate_csv(state: &EngineState, job: &str) -> Result<(String, usize), String> {
    state.body_readable()?;
    let estimate = read_estimate(state, job)?;
    Ok((estimate.csv(), estimate.rows.len() + 1 + 2 * usize::from(estimate.phase_totals.is_some())))
}

impl Estimate {
    fn csv(&self) -> String {
        fn record(csv: &mut String, fields: impl IntoIterator<Item = String>) {
            csv.push_str(
                &fields
                    .into_iter()
                    .map(|field| csv_field(&field))
                    .collect::<Vec<_>>()
                    .join(","),
            );
            csv.push_str("\r\n");
        }
        let mut csv = String::new();
        record(
            &mut csv,
            ["Row", "Job", "Review", "Weld", "Setup", "Pinned procedure"]
                .into_iter()
                .chain(MEASURES.map(|(label, _)| label))
                .chain([
                    "Deposit density (g/cm3)",
                    "Deposit density source",
                    "Findings",
                ])
                .map(str::to_owned),
        );
        let status = if self.current { "Current" } else { "Stale" };
        let mut row = |kind: &str,
                       weld: &str,
                       setup: &str,
                       procedure: &str,
                       amounts: &Amounts,
                       density: Option<&Density>,
                       findings: &[String]| {
            record(
                &mut csv,
                [kind, self.job.as_str(), status, weld, setup, procedure]
                    .into_iter()
                    .map(str::to_owned)
                    .chain(MEASURES.map(|(_, measure)| {
                        measure(amounts).map_or_else(String::new, |v| v.to_string())
                    }))
                    .chain([
                        density.map_or_else(String::new, |d| d.value_g_cm3.to_string()),
                        density.map_or_else(String::new, |d| d.source.clone()),
                        findings.join("; "),
                    ]),
            );
        };
        for weld in &self.rows {
            let mut tack_findings = Vec::new();
            let (kind, findings) = if let Some(target) = &weld.tack_for {
                tack_findings.push(format!("Prepares {target}"));
                tack_findings.extend(weld.findings.iter().cloned());
                ("Tack", tack_findings.as_slice())
            } else {
                ("Weld", weld.findings.as_slice())
            };
            row(
                kind,
                &weld.weld,
                &weld.setup,
                &weld.procedure,
                &weld.amounts,
                weld.density.as_ref(),
                findings,
            );
        }
        if let Some(phases) = &self.phase_totals {
            for (name, phase) in [("Tack subtotal", &phases.tack), ("Deposition subtotal", &phases.deposition)] {
                row(name, "", "", "", &phase.amounts, None, &phase.findings);
            }
        }
        row("Total", "", "", "", &self.totals, None, &self.findings);
        csv
    }

    pub(super) fn row_lines(&self, index: usize, paper: bool) -> Vec<String> {
        let row = &self.rows[index];
        let mut lines = display_lines(&row.amounts, paper);
        if let Some(density) = &row.density {
            lines.push(format!(
                "{} · {} g/cm³",
                density.source,
                display_number(density.value_g_cm3)
            ));
        }
        lines.extend(row.findings.iter().cloned());
        lines
    }

    pub(super) fn total_lines(&self, paper: bool) -> Vec<String> {
        let mut lines: Vec<_> = display_lines(&self.totals, paper)
            .into_iter()
            .chain(self.findings.iter().cloned())
            .collect();
        if let Some(phases) = &self.phase_totals {
            for (name, phase) in [("Tack subtotal", &phases.tack), ("Deposition subtotal", &phases.deposition)] {
                let mut quantities = display_lines(&phase.amounts, paper);
                if paper {
                    let transfer = quantities.remove(1);
                    quantities[0] = format!("{name} · {}    |    {transfer}", quantities[0]);
                } else {
                    lines.push(name.into());
                }
                lines.extend(quantities);
                lines.extend(phase.findings.iter().cloned());
            }
        }
        lines
    }
}

// Keep estimates easy to scan while preserving the full value in the SDK and CSV.
fn display_number(value: f64) -> String {
    if value == 0.0 {
        return "0".into();
    }
    let magnitude = value.abs();
    if !(1e-6..1e6).contains(&magnitude) {
        return format!("{value:.5e}");
    }
    let places = (5.0 - magnitude.log10().floor()).max(0.0) as usize;
    let text = format!("{value:.places$}");
    if places == 0 {
        text
    } else {
        text.trim_end_matches('0').trim_end_matches('.').into()
    }
}

fn display_lines(amounts: &Amounts, paper: bool) -> Vec<String> {
    let mut lines: Vec<_> = MEASURES
        .iter()
        .map(|(label, measure)| {
            let value = measure(amounts).map_or_else(|| "Unavailable".into(), display_number);
            format!("{label} · {value}")
        })
        .collect();
    if paper {
        let details = lines.split_off(2);
        lines.extend(details.chunks(2).map(|pair| pair.join("    |    ")));
    }
    lines
}

#[derive(Default)]
pub(super) struct Pane {
    cache: Option<(InputStamp, String, Result<Estimate, String>)>,
}

impl Pane {
    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        state: &EngineState,
        job: &str,
        prefix: &str,
        hits: &mut HashMap<String, egui::Rect>,
        saves: &mut Vec<SaveRequest>,
    ) {
        let response = ui.collapsing("Job estimate", |ui| {
            let stamp = input_stamp(state);
            if self
                .cache
                .as_ref()
                .is_none_or(|(prior, id, _)| *prior != stamp || id != job)
            {
                self.cache = Some((stamp, job.to_owned(), state.body_readable().and_then(|_| read_estimate(state, job))));
            }
            let (_, _, result) = self.cache.as_ref().expect("estimate cache was populated");
            let estimate = match result {
                Ok(estimate) => estimate,
                Err(reason) => {
                    ui.label(reason);
                    return;
                }
            };
            ui.label(estimate.notice);
            let save = ui.add(crate::ui_kit::Button::new("Save estimate CSV"));
            let visible = save.rect.intersect(ui.clip_rect());
            if visible.is_positive() {
                hits.insert(format!("{prefix}:estimate-export"), visible);
            }
            if save.clicked() {
                saves.push(SaveRequest {
                    title: "Export weld job estimate".into(),
                    file_name: "weld-job-estimate.csv".into(),
                    body: SaveBody::NewText(estimate.csv()),
                });
            }
            ui.strong(if estimate.current {
                "Job totals"
            } else {
                "Stale job totals"
            });
            for line in estimate.total_lines(false) {
                ui.label(line);
            }
            for (index, row) in estimate.rows.iter().enumerate() {
                let phase = row.tack_for.as_ref().map_or_else(String::new, |target| format!(" · Tack for {target}"));
                let row_header = ui.collapsing(
                    format!("{} · {} · {}{phase}", weld_label(&row.weld, row.groove_pass.as_ref()), row.setup, row.procedure),
                    |ui| {
                        for line in estimate.row_lines(index, false) {
                            ui.label(line);
                        }
                    },
                );
                let visible = row_header.header_response.rect.intersect(ui.clip_rect());
                if visible.is_positive() {
                    hits.insert(format!("{prefix}:estimate-row:{}", row.weld), visible);
                }
            }
        });
        let visible = response.header_response.rect.intersect(ui.clip_rect());
        if visible.is_positive() {
            hits.insert(format!("{prefix}:estimate"), visible);
        }
    }
}
