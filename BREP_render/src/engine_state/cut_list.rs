//! Blank stock from the accepted history run. Machining does not shorten a blank.
use super::EngineState;
use brep_kernel::feature_pipeline::{MemberBend, MemberBendEndTrim, MemberBendProfile, MemberBendSection, MemberBendStations};
use serde_json::{json, Value};

pub(super) const BEND_SCHEDULE_COLUMNS: [&str; 12] = [
    "Member", "Path", "Bend", "Section", "Radius (mm)", "Turn (deg)",
    "Start station (mm)", "End station (mm)", "Start trim (mm)", "End trim (mm)",
    "Finished (mm)", "Blank (mm)",
];

pub(super) fn csv_text(text: &str) -> String {
    // Keep material names literal even when opened by a spreadsheet.
    let protect = text.trim_start().starts_with(['=', '+', '-', '@']);
    format!("\"{}{}\"", if protect { "'" } else { "" }, text.replace('"', "\"\""))
}

/// Fill the schedule's single-arc stations and uncut lengths for table exports.
fn schedule_dimensions(bend: &MemberBend) -> (MemberBendStations, MemberBendEndTrim) {
    let arc_length = bend.centerline_length_mm;
    let stations = bend.stations.clone().unwrap_or(MemberBendStations {
        bend_number: 1,
        start_mm: 0.0,
        end_mm: arc_length,
        total_length_mm: arc_length,
    });
    let trim = bend.end_trim.unwrap_or(MemberBendEndTrim {
        finished_length_mm: bend.stock_plan.map_or(stations.total_length_mm, |plan| plan.finished_length_mm),
        start_offset_mm: 0.0,
        end_offset_mm: 0.0,
    });
    (stations, trim)
}

impl EngineState {
    pub fn has_member_cuts(&self) -> bool { !self.member_cuts.is_empty() }

    pub fn member_bends(&self) -> &[MemberBend] {
        &self.member_bends
    }

    /// A bend row is selectable only where some of its swept faces still draw.
    pub fn bend_span_selectable(&self, member: &str, path: &str) -> bool {
        !self.run_pending() && self.bend_display_faces(member, path).next().is_some()
    }

    /// Select the surviving faces from this directed span using normal emphasis.
    pub fn select_bend_span(&mut self, member: &str, path: &str) {
        if self.run_pending() {
            return;
        }
        let faces: Vec<_> = self.bend_display_faces(member, path).cloned().collect();
        if !faces.is_empty() {
            self.clear_selection();
            self.set_selection(&[], &faces, &[], &[]);
        }
    }

    /// A viewport face pick uses the same selection as a pick from the schedule.
    pub fn bend_span_selected(&self, member: &str, path: &str) -> bool {
        !self.run_pending() && self.bend_display_faces(member, path)
            .any(|face| self.emphasis.selected_faces.contains(face))
    }

    fn bend_display_faces<'a>(
        &'a self, member: &str, path: &str,
    ) -> impl Iterator<Item = &'a String> {
        let group = self.member_bend_faces.get(member).and_then(|rows| rows.get(path));
        self.scene.solid(member).zip(group).filter(|(solid, _)| solid.visible)
            .into_iter()
            .flat_map(|(solid, faces)| {
                solid.faces.iter().enumerate().filter_map(move |(index, face)| {
                    (solid.visibility.is_face_visible(index) && faces.contains(&face.name))
                        .then_some(&face.name)
                })
            })
    }

    pub(super) fn clear_bend_face_selection(&mut self) {
        // Face names can be reused for a different span in a rebuilt member.
        // A viewport multi-pick can also contain unrelated faces or edges.
        if self.emphasis.selected_faces.is_empty() || self.selected_feature().is_some() {
            return;
        }
        let count = self.emphasis.selected_faces.len();
        for face in self.member_bend_faces.values().flat_map(|rows| rows.values()).flatten() {
            self.emphasis.selected_faces.remove(face);
        }
        if self.emphasis.selected_faces.len() != count {
            self.emphasis.generation = self.emphasis.generation.wrapping_add(1);
            self.dirty = true;
        }
    }

    /// The fabrication dimensions of each bend for a drawing table.
    pub(super) fn bend_schedule_table<'a>(bends: impl IntoIterator<Item = &'a MemberBend>) -> Vec<Vec<String>> {
        let mut rows = vec![BEND_SCHEDULE_COLUMNS.map(str::to_owned).to_vec()];
        for bend in bends {
            let section = match &bend.profile {
                MemberBendProfile::Hollow { section, wall_mm } => match section {
                    MemberBendSection::Round { diameter_mm } => format!("Ø{diameter_mm} × {wall_mm}"),
                    MemberBendSection::Rectangular { width_mm, height_mm, .. } => {
                        format!("{width_mm} × {height_mm} × {wall_mm}")
                    }
                },
                MemberBendProfile::Company { company_section } => {
                    format!("{} · {}", company_section.code, company_section.revision)
                }
            };
            let (stations, trim) = schedule_dimensions(bend);
            rows.push(vec![
                bend.id.clone(),
                bend.path.clone(),
                stations.bend_number.to_string(),
                section,
                bend.radius_mm.to_string(),
                bend.angle_deg.to_string(),
                stations.start_mm.to_string(),
                stations.end_mm.to_string(),
                trim.start_offset_mm.to_string(),
                trim.end_offset_mm.to_string(),
                trim.finished_length_mm.to_string(),
                bend.stock_plan.map(|plan| plan.planned_blank_length_mm.to_string()).unwrap_or_default(),
            ]);
        }
        rows
    }

    /// The panel's solved bends, in member history order and then directed path order.
    pub fn export_bend_schedule_csv(&self) -> Result<String, String> {
        self.body_readable()?;
        Ok(Self::bend_schedule_csv(self.member_bends()).0)
    }

    pub(super) fn bend_schedule_csv<'a>(bends: impl IntoIterator<Item = &'a MemberBend>) -> (String, usize) {
        use super::bom::csv_field;

        let mut csv = concat!(
            "Member,Path,Bend,Section,Section code,Section revision,Insertion datum,",
            "Diameter (mm),Width (mm),Height (mm),Wall (mm),Section roll (deg),",
            "Radius (mm),Turn (deg),Arc length (mm),Start station (mm),End station (mm),",
            "Authored length (mm),Start trim offset (mm),End trim offset (mm),",
            "Finished length (mm),Shop allowance (mm),Planned blank length (mm),",
            "Start X (mm),Start Y (mm),Start Z (mm),End X (mm),End Y (mm),End Z (mm),",
            "Axis X,Axis Y,Axis Z,Bend plane change (deg)\r\n",
        ).to_owned();
        let mut count = 0;
        for bend in bends {
            let [mut code, mut revision, mut insertion, mut diameter, mut width, mut height, mut wall, mut roll] =
                std::array::from_fn(|_| String::new());
            let section = match &bend.profile {
                MemberBendProfile::Hollow { section, wall_mm } => {
                    wall = wall_mm.to_string();
                    match section {
                        MemberBendSection::Round { diameter_mm } => {
                            diameter = diameter_mm.to_string();
                            "Round"
                        }
                        MemberBendSection::Rectangular { width_mm, height_mm, roll_deg } => {
                            width = width_mm.to_string();
                            height = height_mm.to_string();
                            roll = roll_deg.to_string();
                            "Rectangular"
                        }
                    }
                }
                MemberBendProfile::Company { company_section } => {
                    code = csv_field(&company_section.code);
                    revision = csv_field(&company_section.revision);
                    insertion = csv_field(&company_section.insertion);
                    roll = company_section.roll_deg.to_string();
                    "Company"
                }
            };
            let arc_length = bend.centerline_length_mm;
            let (stations, trim) = schedule_dimensions(bend);
            let MemberBendStations { bend_number: number, start_mm: start, end_mm: end, total_length_mm: authored } = stations;
            let MemberBendEndTrim { start_offset_mm: start_trim, end_offset_mm: end_trim, finished_length_mm: finished } = trim;
            let plan = bend.stock_plan;
            let allowance = plan.map(|plan| plan.allowance_mm.to_string()).unwrap_or_default();
            let blank = plan.map(|plan| plan.planned_blank_length_mm.to_string()).unwrap_or_default();
            let plane_change = bend.company_frame.map(|frame| frame.plane_change_deg.to_string()).unwrap_or_default();
            let [sx, sy, sz] = bend.start_mm;
            let [ex, ey, ez] = bend.end_mm;
            let [ax, ay, az] = bend.axis;
            use std::fmt::Write;
            write!(
                csv,
                "{},{},{number},{section},{code},{revision},{insertion},{diameter},{width},{height},{wall},{roll},\
                 {},{},{arc_length},{start},{end},{authored},{start_trim},{end_trim},{finished},{allowance},{blank},\
                 {sx},{sy},{sz},{ex},{ey},{ez},{ax},{ay},{az},{plane_change}\r\n",
                csv_field(&bend.id), csv_field(&bend.path), bend.radius_mm, bend.angle_deg,
            ).expect("writing to a String succeeds");
            count += 1;
        }
        (csv, count)
    }

    /// Both the native panel and automation consume the same rows, in first-use order.
    pub fn cut_list(&self) -> Value {
        let mut groups = Vec::new();
        let mut indices = std::collections::HashMap::new();
        for cut in &self.member_cuts {
            let material = self.metadata.attribute(&cut.id, "material").map(str::to_owned)
                .or_else(|| self.owning_part_attributes(&cut.id)?["Material"].as_str().map(str::to_owned))
                .filter(|name|!name.is_empty() || cut.company.is_none())
                .or_else(||cut.company.as_ref().map(|s|s.material.clone()))
                .unwrap_or_default();
            let density = self.solid_density(&cut.id).map(|(value,_)| value);
            // A reused code and revision must never merge distinct stock.
            let company=cut.company.as_ref().map(|s|serde_json::json!(s.shape).to_string()+match s.units {
                brep_kernel::feature_pipeline::frame_section::Units::Millimetres=>"mm",
                brep_kernel::feature_pipeline::frame_section::Units::Inches=>"in",
            });
            let key = (&cut.section,company, cut.length.to_bits(), cut.slopes.map(|s| s.map(f64::to_bits)),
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
