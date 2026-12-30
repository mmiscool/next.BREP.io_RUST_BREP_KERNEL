//! Offline allocation of issued straight-member blanks to finite stock.
use super::{EngineState, cut_list::csv_text};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub(crate) const KEY: &str = "stockPlan";
const VERSION: u32 = 1;
const MAX_CUTS: usize = 2048;
const MAX_ENTRIES: usize = 256;
const MAX_LENGTH: f64 = 1e9;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct StockGroup {
    pub key: String,
    pub profile: String,
    pub material: String,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub(super) struct StockDemand {
    pub group: StockGroup,
    pub blank: String,
    pub piece: String,
    pub member: String,
    pub long_point_mm: f64,
    pub slopes: [[f64; 2]; 2],
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub(super) struct IssuedStock {
    pub revision: u64,
    pub demand: Vec<StockDemand>,
    pub excluded: Vec<String>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum StockKind {
    Remnant,
    #[default]
    Bar,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct StockEntry {
    pub name: String,
    pub group: String,
    pub kind: StockKind,
    pub length_mm: f64,
    pub quantity: u32,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct StockInput {
    pub entries: Vec<StockEntry>,
    pub kerf_mm: f64,
    pub end_trim_mm: f64,
    pub min_remnant_mm: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct StockCut {
    pub group: StockGroup,
    pub blank: String,
    pub piece: String,
    pub member: String,
    pub long_point_mm: f64,
    pub angle_deg: [f64; 2],
    pub clock_deg: [f64; 2],
    pub kerf_axial_mm: [f64; 2],
    pub consumed_mm: f64,
}

impl StockCut {
    fn from_demand(demand: &StockDemand, kerf: f64) -> Result<Self, String> {
        let gradients = demand.slopes.map(|[x, y]| x.hypot(y));
        let kerf_axial_mm = gradients.map(|gradient| kerf * gradient.hypot(1.0));
        let consumed_mm = demand.long_point_mm + kerf_axial_mm.iter().sum::<f64>();
        if !consumed_mm.is_finite() || demand.long_point_mm <= 0.0 {
            return Err(format!(
                "{} ({}): invalid issued cut length or angle",
                demand.blank, demand.member
            ));
        }
        Ok(Self {
            group: demand.group.clone(),
            blank: demand.blank.clone(),
            piece: demand.piece.clone(),
            member: demand.member.clone(),
            long_point_mm: demand.long_point_mm,
            angle_deg: gradients.map(|gradient| gradient.atan().to_degrees()),
            clock_deg: demand.slopes.map(|[x, y]| y.atan2(x).to_degrees()),
            kerf_axial_mm,
            consumed_mm,
        })
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct UsedBar {
    pub entry: String,
    pub number: u32,
    pub kind: StockKind,
    pub group: StockGroup,
    pub length_mm: f64,
    pub remnant_mm: f64,
    pub waste_mm: f64,
    pub cuts: Vec<StockCut>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Shortage {
    pub cut: StockCut,
    pub reason: String,
}

/// Whether a saved stock plan is one this version reads.
pub(crate) fn reads(block: &serde_json::Value) -> bool {
    block["version"].as_u64() == Some(u64::from(VERSION)) && StockPlan::deserialize(block).is_ok()
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct StockPlan {
    pub version: u32,
    pub issue_revision: u64,
    pub input: StockInput,
    pub used_bars: Vec<UsedBar>,
    pub shortages: Vec<Shortage>,
    pub excluded: Vec<String>,
    pub waste_percent: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct StockReport {
    pub issue_revision: Option<u64>,
    pub issue_status: &'static str,
    pub plan_status: &'static str,
    pub groups: Vec<StockGroup>,
    pub plan: Option<StockPlan>,
}

struct Bin {
    entry: usize,
    free: f64,
    cuts: Vec<usize>,
}

fn length_valid(value: f64) -> bool {
    (0.0..=MAX_LENGTH).contains(&value)
}

fn groups(issue: &IssuedStock) -> BTreeMap<&str, &StockGroup> {
    issue
        .demand
        .iter()
        .map(|cut| (cut.group.key.as_str(), &cut.group))
        .collect()
}

fn allocate(issue: &IssuedStock, input: StockInput) -> Result<StockPlan, String> {
    for (label, value) in [
        ("Saw kerf", input.kerf_mm),
        ("End trim", input.end_trim_mm),
        ("Minimum remnant", input.min_remnant_mm),
    ] {
        if !length_valid(value) {
            return Err(format!(
                "{label} must be a length from 0 to {MAX_LENGTH} mm"
            ));
        }
    }
    if issue.demand.is_empty() || issue.demand.len() > MAX_CUTS {
        return Err(format!(
            "Issue between 1 and {MAX_CUTS} straight blanks to plan stock"
        ));
    }
    if input.entries.len() > MAX_ENTRIES {
        return Err(format!("Use at most {MAX_ENTRIES} inventory entries"));
    }
    let groups = groups(issue);
    let mut names = BTreeSet::new();
    for entry in &input.entries {
        if entry.name.trim().is_empty()
            || entry.name.chars().any(char::is_control)
            || !names.insert(entry.name.trim())
        {
            return Err(format!(
                "Expected a unique stock entry name, got '{}'",
                entry.name
            ));
        }
        if !groups.contains_key(entry.group.as_str()) {
            return Err(format!(
                "{}: stock profile and material are outside this issue",
                entry.name
            ));
        }
        if !length_valid(entry.length_mm) || entry.length_mm == 0.0 {
            return Err(format!(
                "{}: enter a positive stock length up to {MAX_LENGTH} mm",
                entry.name
            ));
        }
    }

    let mut cuts = issue
        .demand
        .iter()
        .map(|row| StockCut::from_demand(row, input.kerf_mm))
        .collect::<Result<Vec<_>, _>>()?;
    cuts.sort_by(|a, b| {
        b.consumed_mm
            .total_cmp(&a.consumed_mm)
            .then_with(|| (&a.blank, &a.piece, &a.member).cmp(&(&b.blank, &b.piece, &b.member)))
    });
    let mut order: Vec<_> = (0..input.entries.len()).collect();
    order.sort_by(|&a, &b| {
        let (a, b) = (&input.entries[a], &input.entries[b]);
        a.kind
            .cmp(&b.kind)
            .then_with(|| a.length_mm.total_cmp(&b.length_mm))
            .then_with(|| a.name.cmp(&b.name))
    });
    let trim = 2.0 * input.end_trim_mm;
    let mut available: Vec<_> = input.entries.iter().map(|entry| entry.quantity).collect();
    let mut bins = Vec::<Bin>::new();
    let place = |index: usize, bins: &mut Vec<Bin>, available: &mut [u32]| {
        let cut = &cuts[index];
        let compatible = |entry: usize| input.entries[entry].group == cut.group.key;
        if let Some(bin) = bins
            .iter_mut()
            .find(|bin| compatible(bin.entry) && bin.free >= cut.consumed_mm)
        {
            bin.free -= cut.consumed_mm;
            bin.cuts.push(index);
            return true;
        }
        if let Some(&entry) = order.iter().find(|&&entry| {
            compatible(entry)
                && available[entry] > 0
                && input.entries[entry].length_mm - trim >= cut.consumed_mm
        }) {
            available[entry] -= 1;
            bins.push(Bin {
                entry,
                free: input.entries[entry].length_mm - trim - cut.consumed_mm,
                cuts: vec![index],
            });
            return true;
        }
        false
    };
    let mut unplaced: Vec<_> = (0..cuts.len())
        .filter(|&index| !place(index, &mut bins, &mut available))
        .collect();

    // Try closing each used bar by first-fitting all of its cuts elsewhere
    // in descending demand order. Commit the moves only if the bar empties.
    for index in (0..bins.len()).rev() {
        let entry = bins[index].entry;
        let mut free: Vec<_> = bins.iter().map(|bin| bin.free).collect();
        let mut moves = Vec::new();
        let mut from = bins[index].cuts.clone();
        from.sort_unstable();
        for &cut in &from {
            let Some(to) = bins.iter().enumerate().position(|(to, bin)| {
                to != index
                    && input.entries[bin.entry].group == input.entries[entry].group
                    && free[to] >= cuts[cut].consumed_mm
            }) else {
                break;
            };
            free[to] -= cuts[cut].consumed_mm;
            moves.push((cut, to));
        }
        if moves.len() == from.len() {
            for (cut, to) in moves {
                bins[to].cuts.push(cut);
                bins[to].free = free[to];
            }
            bins.remove(index);
            available[entry] += 1;
        }
    }
    unplaced.retain(|&index| !place(index, &mut bins, &mut available));

    let mut count = vec![0; input.entries.len()];
    let used_bars: Vec<_> = bins
        .into_iter()
        .map(|bin| {
            let entry = &input.entries[bin.entry];
            count[bin.entry] += 1;
            let remnant_mm = if bin.free >= input.min_remnant_mm {
                bin.free
            } else {
                0.0
            };
            let parts: Vec<_> = bin
                .cuts
                .into_iter()
                .map(|index| cuts[index].clone())
                .collect();
            let waste_mm = trim
                + (bin.free - remnant_mm)
                + parts
                    .iter()
                    .map(|cut| cut.kerf_axial_mm.iter().sum::<f64>())
                    .sum::<f64>();
            UsedBar {
                entry: entry.name.clone(),
                number: count[bin.entry],
                kind: entry.kind,
                group: groups[entry.group.as_str()].clone(),
                length_mm: entry.length_mm,
                remnant_mm,
                waste_mm,
                cuts: parts,
            }
        })
        .collect();
    let shortages = unplaced
        .into_iter()
        .map(|index| {
            let cut = cuts[index].clone();
            let reason = if input
                .entries
                .iter()
                .any(|entry| entry.group == cut.group.key && entry.quantity > 0)
            {
                format!("No remaining bar fits {} mm after trim", cut.consumed_mm)
            } else {
                "No stock on hand for this profile and material".into()
            };
            Shortage { cut, reason }
        })
        .collect();
    let stock_length: f64 = used_bars.iter().map(|bar| bar.length_mm).sum();
    let waste_percent = (stock_length > 0.0)
        .then(|| used_bars.iter().map(|bar| bar.waste_mm).sum::<f64>() / stock_length * 100.0);
    Ok(StockPlan {
        version: VERSION,
        issue_revision: issue.revision,
        input,
        used_bars,
        shortages,
        excluded: issue.excluded.clone(),
        waste_percent,
    })
}

impl EngineState {
    pub fn has_stock_plan(&self) -> bool {
        self.history.document_block(KEY).is_some()
    }

    fn stock_issue_status(&self, ledger: Option<&super::marks::Ledger>) -> &'static str {
        let Some(ledger) = ledger else {
            return "UNISSUED";
        };
        if ledger.stock.is_none() {
            "REISSUE"
        } else if self.run_pending() || self.shop_revision() != ledger.model {
            "STALE"
        } else {
            "CURRENT"
        }
    }

    pub fn stock_plan(&self) -> Result<StockReport, String> {
        let state = self.sheet_state();
        let issue = state.shop.as_ref().and_then(|ledger| ledger.stock.as_ref());
        let issue_status = self.stock_issue_status(state.shop.as_ref());
        let plan: Option<StockPlan> = self
            .history
            .document_block(KEY)
            .map(|value| {
                if value["version"].as_u64() != Some(u64::from(VERSION)) {
                    return Err("Unsupported stock plan version".into());
                }
                serde_json::from_value(value.clone())
                    .map_err(|error| format!("Invalid saved stock plan: {error}"))
            })
            .transpose()?;
        let issue_revision = issue.map(|issue| issue.revision);
        let plan_status = match &plan {
            None => "UNPLANNED",
            Some(plan)
                if issue_status == "CURRENT" && issue_revision == Some(plan.issue_revision) =>
            {
                "CURRENT"
            }
            Some(_) => "STALE",
        };
        let groups = issue
            .map(|issue| groups(issue).into_values().cloned().collect())
            .unwrap_or_default();
        Ok(StockReport {
            issue_revision,
            issue_status,
            plan_status,
            groups,
            plan,
        })
    }

    pub fn save_stock_plan(
        &mut self,
        expected_issue: u64,
        input: StockInput,
    ) -> Result<StockReport, String> {
        if let Some(reason) = self.history.locked() {
            return Err(reason.into());
        }
        self.history.block_readable(KEY)?;
        let state = self.sheet_state();
        if self.stock_issue_status(state.shop.as_ref()) != "CURRENT" {
            return Err("Issue current member marks before planning stock".into());
        }
        let issue = state
            .shop
            .and_then(|ledger| ledger.stock)
            .ok_or("Missing issued stock data")?;
        if issue.revision != expected_issue {
            return Err(
                "The issued marks changed. Review the current stock groups before saving".into(),
            );
        }
        let plan = allocate(&issue, input)?;
        let value = serde_json::to_value(plan).map_err(|error| error.to_string())?;
        if self.history.document_block(KEY) != Some(&value) {
            self.history.set_document_block(KEY, Some(value), None);
            self.dirty = true;
        }
        self.stock_plan()
    }

    pub fn export_stock_plan_csv(&self) -> Result<(String, usize), String> {
        self.body_readable()?;
        let report = self.stock_plan()?;
        let plan = report.plan.ok_or("Save a stock plan before exporting")?;
        Ok(plan.csv(report.plan_status))
    }
}

impl StockPlan {
    fn csv(&self, status: &str) -> (String, usize) {
        let mut output = String::from(concat!(
            "Status,Issue revision,Row,Stock entry,Stock number,Kind,Profile,Material,Stock length (mm),Cut order,",
            "Blank,Piece,Member,Long point (mm),Start angle (deg),Start clock (deg),End angle (deg),End clock (deg),",
            "Start kerf (mm),End kerf (mm),Consumed (mm),End trim per end (mm),Remnant (mm),Waste (mm),",
            "Used bars,Waste %,Finding\r\n"
        ));
        let mut rows = 0;
        let mut add = |row: [&str; 27]| {
            let cells = row
                .iter()
                .enumerate()
                .map(|(column, value)| match column {
                    1 | 4 | 8 | 9 | 13..=25 => (*value).to_owned(),
                    _ => csv_text(value),
                })
                .collect::<Vec<_>>();
            output.push_str(&cells.join(","));
            output.push_str("\r\n");
            rows += 1;
        };
        let revision = self.issue_revision.to_string();
        add([
            status,
            &revision,
            "Summary",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            "",
            &self.input.end_trim_mm.to_string(),
            "",
            "",
            &self.used_bars.len().to_string(),
            &self
                .waste_percent
                .map(|value| value.to_string())
                .unwrap_or_default(),
            "",
        ]);
        for bar in &self.used_bars {
            let number = bar.number.to_string();
            let kind = match bar.kind {
                StockKind::Bar => "Bar",
                StockKind::Remnant => "Remnant",
            };
            add([
                status,
                &revision,
                "Stock",
                &bar.entry,
                &number,
                kind,
                &bar.group.profile,
                &bar.group.material,
                &bar.length_mm.to_string(),
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                &bar.remnant_mm.to_string(),
                &bar.waste_mm.to_string(),
                "",
                "",
                "",
            ]);
            for (index, cut) in bar.cuts.iter().enumerate() {
                add([
                    status,
                    &revision,
                    "Cut",
                    &bar.entry,
                    &number,
                    kind,
                    &cut.group.profile,
                    &cut.group.material,
                    &bar.length_mm.to_string(),
                    &(index + 1).to_string(),
                    &cut.blank,
                    &cut.piece,
                    &cut.member,
                    &cut.long_point_mm.to_string(),
                    &cut.angle_deg[0].to_string(),
                    &cut.clock_deg[0].to_string(),
                    &cut.angle_deg[1].to_string(),
                    &cut.clock_deg[1].to_string(),
                    &cut.kerf_axial_mm[0].to_string(),
                    &cut.kerf_axial_mm[1].to_string(),
                    &cut.consumed_mm.to_string(),
                    "",
                    "",
                    "",
                    "",
                    "",
                    "",
                ]);
            }
        }
        for shortage in &self.shortages {
            let cut = &shortage.cut;
            add([
                status,
                &revision,
                "Shortage",
                "",
                "",
                "",
                &cut.group.profile,
                &cut.group.material,
                "",
                "",
                &cut.blank,
                &cut.piece,
                &cut.member,
                &cut.long_point_mm.to_string(),
                &cut.angle_deg[0].to_string(),
                &cut.clock_deg[0].to_string(),
                &cut.angle_deg[1].to_string(),
                &cut.clock_deg[1].to_string(),
                &cut.kerf_axial_mm[0].to_string(),
                &cut.kerf_axial_mm[1].to_string(),
                &cut.consumed_mm.to_string(),
                "",
                "",
                "",
                "",
                "",
                &shortage.reason,
            ]);
        }
        for member in &self.excluded {
            add([
                status,
                &revision,
                "Excluded",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                member,
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "Outside straight-member stock",
            ]);
        }
        (output, rows)
    }
}

