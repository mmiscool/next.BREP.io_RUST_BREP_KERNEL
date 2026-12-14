//! Blank stock from the accepted history run. Machining does not shorten a blank.
use super::EngineState;
use serde_json::{json, Value};

pub(super) fn csv_text(text: &str) -> String {
    // Keep material names literal even when opened by a spreadsheet.
    let protect = text.trim_start().starts_with(['=', '+', '-', '@']);
    format!("\"{}{}\"", if protect { "'" } else { "" }, text.replace('"', "\"\""))
}

impl EngineState {
    pub fn has_member_cuts(&self) -> bool { !self.member_cuts.is_empty() }

    /// Both the native panel and automation consume the same rows, in first-use order.
    pub fn cut_list(&self) -> Value {
        let mut groups = Vec::new();
        let mut indices = std::collections::HashMap::new();
        for cut in &self.member_cuts {
            let material = self.metadata.attribute(&cut.id, "material").map(str::to_owned)
                .or_else(|| self.owning_part_attributes(&cut.id)?["Material"].as_str().map(str::to_owned))
                .unwrap_or_default();
            let density = self.solid_density(&cut.id).map(|(value,_)| value);
            let key = (&cut.section, cut.length.to_bits(), cut.slopes.map(|s| s.map(f64::to_bits)),
                material.clone(), density.map(f64::to_bits));
            let index = *indices.entry(key).or_insert_with(|| {
                groups.push((cut, material, density, Vec::new()));
                groups.len()-1
            });
            groups[index].3.push(&cut.id);
        }
        let mut csv = "Item,Profile,Material,Length (mm),Angle 1 (deg),Angle 2 (deg),Clock 1 (deg),Clock 2 (deg),Quantity,Mass (kg)\r\n".to_owned();
        let mut cuts = Vec::new();
        for (cut,material,density,members) in groups {
            let item = cuts.len()+1;
            let qty = members.len();
            let mass = density.map(|d| d*cut.volume*1e-6*qty as f64).filter(|v| v.is_finite());
            let [a,b] = cut.slopes.map(|[x,y]| x.hypot(y).atan().to_degrees());
            let [c,d] = cut.slopes.map(|[x,y]| y.atan2(x).to_degrees());
            csv.push_str(&format!("{item},{},{},{},{a},{b},{c},{d},{qty},{}\r\n",csv_text(&cut.section),
                csv_text(&material),cut.length,mass.map(|m| m.to_string()).unwrap_or_default()));
            cuts.push(json!({"item":item,"profile":cut.section,"material":material,"lengthMm":cut.length,
                "angle1":a,"angle2":b,"clock1":c,"clock2":d,"quantity":qty,"massKg":mass,"members":members}));
        }
        json!({"cuts":cuts,"csv":csv})
    }
}
