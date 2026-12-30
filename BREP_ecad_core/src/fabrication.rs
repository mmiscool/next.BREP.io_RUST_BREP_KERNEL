//! Manufacturing outputs: Gerber X2 layers, Excellon drill files, and a zip bundle.
//!
//! Every file shares one origin, the lower-left corner of the board outline, with
//! positive Y up as both formats expect. Board coordinates are Y down, so Y is
//! flipped here and nowhere else. All layers are viewed from the top, as Gerber
//! requires; bottom-side footprints are already mirrored by their placement.
use crate::csv_field;
use crate::board::{Board, Placement, Shape, layer_name};
use crate::graphic::GraphicLayer;
use crate::{Document, Point, part_fields};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

/// Silkscreen stroke width.
pub const SILK_WIDTH: i32 = 150;
/// Stroke width used to draw the board outline.
pub const OUTLINE_WIDTH: i32 = 100;
/// Height of reference designators on the silkscreen.
pub const TEXT_HEIGHT: i32 = 1000;

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FabricationFile {
    pub name: String,
    pub contents: String,
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Fabrication {
    pub files: Vec<FabricationFile>,
    /// Problems worth fixing before ordering boards; the files are still complete.
    pub warnings: Vec<String>,
}
impl Fabrication {
    /// All files in one uncompressed zip archive, as most board houses accept.
    pub fn zip(&self) -> Vec<u8> {
        zip(self
            .files
            .iter()
            .map(|f| (f.name.as_str(), f.contents.as_bytes())))
    }
}

/// What the parts BOM and the pick and place file, always both alike, do with
/// a part not to be fitted ([`crate::Fitting::do_not_populate`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Unfitted {
    /// Not in the file: an assembler that does not read a mark fits no part
    /// that should stay off.
    #[default]
    LeftOut,
    /// In the file, with `DNP` in a last column.
    Marked,
}

impl Document {
    /// Which parts are not to be fitted and what the two assembly files do
    /// with them, for whoever orders. Nothing when every part is fitted.
    pub fn unfitted_note(&self, unfitted: Unfitted) -> Option<String> {
        let mut names: Vec<&str> = self
            .components
            .iter()
            .filter(|c| self.on_board(c) && c.symbol.power_net.is_none() && c.fitting.do_not_populate)
            .filter(|c| !(c.fitting.exclude_from_bom && c.fitting.exclude_from_position_files))
            .map(|c| c.reference.as_str())
            .collect();
        names.sort_by_key(|r| natural(r));
        let what = match unfitted {
            Unfitted::LeftOut => "left out of the parts BOM and the pick and place file",
            Unfitted::Marked => "in the parts BOM and the pick and place file, marked DNP in the last column; check that your assembler reads that column",
        };
        (!names.is_empty()).then(|| format!("Parts not to be fitted are {what}: {}", names.join(", ")))
    }

    /// Gerber and drill files for the board. `name` prefixes every file name.
    /// Parts not to be fitted are left out of its two assembly files.
    pub fn fabrication(&self, name: &str) -> Result<Fabrication, String> {
        self.fabrication_with(name, Unfitted::LeftOut)
    }

    /// [`Self::fabrication`], with parts not to be fitted as `unfitted` says.
    pub fn fabrication_with(&self, name: &str, unfitted: Unfitted) -> Result<Fabrication, String> {
        self.validate()?;
        // A one-layer board has no bottom copper to put a back-side pad on, and
        // drawing it on the top would make a board that is not the design. The
        // design rule check names it; the export refuses it. (Storing the
        // document does not: a refusal there would block every other edit.)
        if self.board.layer_count == 1 {
            if let Some(p) = self.board.placements.iter().find(|p| p.has_back_copper_pad()) {
                let reference = self
                    .components
                    .iter()
                    .find(|c| c.id == p.component)
                    .map_or("A part", |c| c.reference.as_str());
                return Err(format!(
                    "{reference} has pads on the back copper, which a one-layer board does not have: add a second copper layer or move those pads to the front."
                ));
            }
            if let Some(p) = self.board.placements.iter().find(|p| p.footprint.pads.iter().any(|pad| pad.vias.is_some())) {
                let reference = self
                    .components
                    .iter()
                    .find(|c| c.id == p.component)
                    .map_or("A part", |c| c.reference.as_str());
                return Err(format!(
                    "{reference} has vias in its pads, which a one-layer board cannot carry: add a second copper layer or take the vias out of its pads."
                ));
            }
        }
        // The zones are refilled on a copy first: what is sent to be made is the
        // fill the copper as it stands asks for, never a stale one the user forgot
        // to refill.
        let netlist = self.netlist();
        let refilled;
        let board = if self.board.zones.is_empty() {
            &self.board
        } else {
            let mut copy = self.board.clone();
            copy.try_fill_zones(&netlist)?;
            refilled = copy;
            &refilled
        };
        let base: String = name
            .trim()
            .chars()
            .map(|c| {
                if c.is_ascii_alphanumeric() || "-_.".contains(c) {
                    c
                } else {
                    '_'
                }
            })
            .collect();
        let base = if base.is_empty() {
            "board".into()
        } else {
            base
        };
        let origin = Origin::new(board);
        let last = board.layer_count - 1;
        let mut files = vec![];
        let mut add = |suffix: &str, contents: String| {
            files.push(FabricationFile {
                name: format!("{base}-{suffix}"),
                contents,
            })
        };

        for layer in 0..board.layer_count {
            let (name, extension, function) = if layer == 0 {
                ("F_Cu".to_owned(), "gtl".to_owned(), "Copper,L1,Top")
            } else if layer == last {
                ("B_Cu".into(), "gbl".into(), "Copper,L{},Bot")
            } else {
                (
                    format!("In{layer}_Cu"),
                    format!("g{}", layer + 1),
                    "Copper,L{},Inr",
                )
            };
            let function = function.replace("{}", &(u32::from(layer) + 1).to_string());
            add(
                &format!("{name}.{extension}"),
                copper(board, &origin, layer)?.finish(&function, "Positive"),
            );
        }
        for (top, side) in [(true, "F"), (false, "B")] {
            let (letter, position) = if top { ('t', "Top") } else { ('b', "Bot") };
            add(
                &format!("{side}_Mask.g{letter}s"),
                mask(board, &origin, top).finish(&format!("Soldermask,{position}"), "Negative"),
            );
            add(
                &format!("{side}_Paste.g{letter}p"),
                paste(board, &origin, top).finish(&format!("Paste,{position}"), "Positive"),
            );
        }
        let mut unsupported = BTreeSet::new();
        for (top, side) in [(true, "F"), (false, "B")] {
            let (letter, position) = if top { ('t', "Top") } else { ('b', "Bot") };
            let layer = legend(self, &origin, top, &mut unsupported);
            add(
                &format!("{side}_Silkscreen.g{letter}o"),
                layer.finish(&format!("Legend,{position}"), "Positive"),
            );
        }
        let mut profile = Gerber::default();
        profile.select(Aperture::Circle(OUTLINE_WIDTH), Some("Profile"));
        // The outline, then each cutout, each its own closed loop of the profile.
        for ring in board.profile_rings() {
            if let Some(points) = ring.polygon() {
                profile.stroke(points.iter().chain(&points[..1]).map(|p| origin.point(*p)));
            } else {
                profile.analytic_contour(ring.segments()?, origin.offset_nm())?;
            }
        }
        add("Edge_Cuts.gm1", profile.finish("Profile,NP", "Positive"));

        let (plated, unplated, spans) = drills(board, &origin);
        let layers = board.layer_count;
        // Blind and buried vias, one drill file per layer pair, numbered from 1
        // at the top as Gerber X2 numbers copper.
        for ((from, to), holes) in &spans {
            let kind = if *from == 0 || *to + 1 == layers { "Blind" } else { "Buried" };
            let (a, b) = (from + 1, to + 1);
            add(
                &format!("{kind}_{a}_{b}.drl"),
                excellon(holes, &format!("Plated,{a},{b},{kind}"), &format!("Plated,{kind}")),
            );
        }
        add(
            "PTH.drl",
            excellon(&plated, &format!("Plated,1,{layers},PTH"), "Plated,PTH"),
        );
        if !unplated.is_empty() {
            add(
                "NPTH.drl",
                excellon(
                    &unplated,
                    &format!("NonPlated,1,{layers},NPTH"),
                    "NonPlated,NPTH",
                ),
            );
        }

        let mut warnings = vec![];
        if board.zones != self.board.zones {
            warnings.push(
                "The zones' fill was out of date, so these files carry a fresh fill: \
                 fill the zones on the board to see what was sent."
                    .to_owned(),
            );
        }
        let findings = board.drc(&netlist);
        if !findings.is_empty() {
            let unrouted = findings
                .iter()
                .filter(|v| v.kind == crate::board::ViolationKind::Unrouted)
                .count();
            warnings.push(format!(
                "The design rule check has {} finding(s), {unrouted} of them unrouted connections. \
                 Fix them before ordering boards.",
                findings.len()
            ));
        }
        if !unsupported.is_empty() {
            warnings.push(format!(
                "Silkscreen text shows these characters as '?': {}",
                unsupported.iter().collect::<String>()
            ));
        }
        warnings.extend(self.unsettled_notes(unfitted));
        warnings.extend(self.unfitted_note(unfitted));
        add("pos.csv", self.pick_and_place_csv(unfitted));
        add("bom.csv", self.electronics_bom_csv(unfitted));
        let readme = readme(self, &files, &warnings);
        files.push(FabricationFile {
            name: format!("{base}-README.txt"),
            contents: readme,
        });
        Ok(Fabrication { files, warnings })
    }

    /// The pick-and-place (centroid) file, one row per placed part, in the
    /// column convention of JLCPCB's CPL template, which KiCad's own position
    /// export and most assembly houses also accept:
    /// `Designator,Val,Package,Mid X,Mid Y,Rotation,Layer`.
    ///
    /// * Mid X / Mid Y are the footprint's anchor (its origin, where KiCad puts a
    ///   part's position), in millimetres with a `mm` suffix, from the Gerbers'
    ///   own origin: the outline's lower-left corner, Y up.
    /// * Rotation is in degrees, counter-clockwise as seen from the top, 0 to 270.
    ///   A bottom part is reported the same way: the angle of its mirrored
    ///   footprint seen from the top. No assembler-specific bottom-side
    ///   correction is applied.
    /// * Layer is `Top` or `Bottom`.
    ///
    /// Rows are in reference order (`R2` before `R10`). Power symbols have no
    /// part to place and do not appear, nor does a part left out of the
    /// position file ([`crate::Fitting::exclude_from_position_files`]). A part
    /// not fitted is left out too, or marked in an eighth column, `DNP`, as
    /// `unfitted` says; a file with none has the seven alone.
    pub fn pick_and_place_csv(&self, unfitted: Unfitted) -> String {
        let origin = Origin::new(&self.board);
        let mut rows: Vec<(&str, String, bool)> = vec![];
        for placement in &self.board.placements {
            let Some(component) = self.placed_part(placement) else {
                continue;
            };
            if component.fitting.exclude_from_position_files || left_out(component, unfitted) {
                continue;
            }
            let (x, y) = origin.point(placement.at);
            let rotation = (4 - u32::from(placement.rotation % 4)) % 4 * 90;
            rows.push((
                &component.reference,
                [
                    csv_field(&component.reference),
                    csv_field(&component.value),
                    csv_field(&placement.footprint.name),
                    format!("{}mm", millimetres(x / 1000)),
                    format!("{}mm", millimetres(y / 1000)),
                    rotation.to_string(),
                    if placement.bottom { "Bottom" } else { "Top" }.into(),
                ]
                .join(","),
                component.fitting.do_not_populate,
            ));
        }
        rows.sort_by(|a, b| natural(a.0).cmp(&natural(b.0)));
        let marked = rows.iter().any(|(_, _, dnp)| *dnp);
        let mut out = String::from("Designator,Val,Package,Mid X,Mid Y,Rotation,Layer");
        out.push_str(if marked { ",DNP\n" } else { "\n" });
        for (_, row, dnp) in rows {
            out.push_str(&row);
            out.push_str(match (marked, dnp) {
                (false, _) => "\n",
                (true, false) => ",\n",
                (true, true) => ",DNP\n",
            });
        }
        out
    }

    /// The electronics bill of materials: one line per part to buy, with every
    /// reference that uses it, in the column convention of JLCPCB's BOM
    /// template: `Comment,Designator,Footprint,Quantity`. `Comment` is the
    /// part's value, as JLCPCB names it; `Designator` lists the references in
    /// order (`R1,R2,R10`), quoted because it holds commas.
    ///
    /// The parts' own fields follow ([`Self::part_fields`]), a column for each
    /// one that any listed part fills in: manufacturer, manufacturer part
    /// number, supplier, supplier part number and LCSC part number under one
    /// name each however the field spells it, then every other field under its
    /// own name. Parts share a line only when their value, footprint and all
    /// of these agree, so a part with a number is never listed with one that
    /// has another number or none. A document with no such field writes the
    /// four columns alone.
    ///
    /// Every component on the schematic is listed, placed on the board or not:
    /// a part not yet on the board still has to be bought. Its footprint is the
    /// one it would be placed with. Power symbols are not parts and are left out,
    /// and so is a part left out of the bill of materials
    /// ([`crate::Fitting::exclude_from_bom`]). A part not to be fitted is left
    /// out too, or listed on a line marked in a last column, `DNP`, as
    /// `unfitted` says. Lines are in the order of their first reference.
    pub fn electronics_bom_csv(&self, unfitted: Unfitted) -> String {
        type Line = (String, String, bool, BTreeMap<String, String>);
        let mut groups: BTreeMap<Line, Vec<&str>> = BTreeMap::new();
        for component in self.bom_parts(unfitted) {
            let footprint = self
                .board
                .placements
                .iter()
                .find(|p| p.component == component.id)
                .map(|p| p.footprint.name.clone())
                .or_else(|| component.pads.as_ref().map(|f| f.name.clone()))
                .or_else(|| component.symbol.properties.get("Footprint").cloned())
                .unwrap_or_default();
            groups
                .entry((component.value.clone(), footprint, component.fitting.do_not_populate, self.bom_fields(component)))
                .or_default()
                .push(&component.reference);
        }
        let marked = groups.keys().any(|(_, _, dnp, _)| *dnp);
        let headers = part_fields::headers(groups.keys().map(|(_, _, _, fields)| fields));
        let mut lines: Vec<_> = groups.into_iter().collect();
        for (_, references) in &mut lines {
            references.sort_by_key(|r| natural(r));
        }
        lines.sort_by_key(|(_, references)| natural(references[0]));
        let mut out = String::from("Comment,Designator,Footprint,Quantity");
        for header in &headers {
            let _ = write!(out, ",{}", csv_field(header));
        }
        out.push_str(if marked { ",DNP\n" } else { "\n" });
        for ((value, footprint, dnp, fields), references) in lines {
            let _ = write!(
                out,
                "{},{},{},{}",
                csv_field(&value),
                csv_field(&references.join(",")),
                csv_field(&footprint),
                references.len()
            );
            for header in &headers {
                let _ = write!(out, ",{}", csv_field(fields.get(header).map_or("", String::as_str)));
            }
            out.push_str(match (marked, dnp) {
                (false, _) => "\n",
                (true, false) => ",\n",
                (true, true) => ",DNP\n",
            });
        }
        out
    }

    /// The parts the bill of materials lists: the board's, as a sheet's parts
    /// off the board are on the assembly BOM.
    pub(crate) fn bom_parts(&self, unfitted: Unfitted) -> impl Iterator<Item = &crate::Component> {
        self.components.iter().filter(move |c| {
            self.on_board(c) && c.symbol.power_net.is_none() && !c.fitting.exclude_from_bom && !left_out(c, unfitted)
        })
    }

    /// What a part's fields say, by bill-of-materials column.
    pub(crate) fn bom_fields(&self, component: &crate::Component) -> BTreeMap<String, String> {
        // One line of text each: a line break would split the row.
        let said: BTreeMap<String, String> = self
            .part_fields(component.id)
            .iter()
            .filter_map(|(name, value)| Some((one_line(name), one_line(part_fields::said(value)?))))
            .collect();
        part_fields::columns(&said)
    }

    /// The component a board placement mounts, unless it is a power symbol.
    fn placed_part(&self, placement: &Placement) -> Option<&crate::Component> {
        self.components
            .iter()
            .find(|c| c.id == placement.component && c.symbol.power_net.is_none())
    }
}

/// What a bundle's files hold, counted by reading the files themselves: pad
/// flashes on the outer copper, drill hits, the outline's extent and the CSV
/// rows. A host reports these beside an export so a caller can compare them
/// with the board without trusting the writer.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ReadBack {
    /// `D03` flashes in the top and bottom copper files.
    pub top_flashes: usize,
    pub bottom_flashes: usize,
    /// Hits in the plated and non-plated drill files.
    pub plated_holes: usize,
    pub unplated_holes: usize,
    /// Width and height of the Edge_Cuts drawing in millimetres, measured to
    /// the centre of its stroke.
    pub outline_mm: (f64, f64),
    /// Data rows (not the header) of the pick-and-place and BOM files.
    pub placements: usize,
    pub bom_lines: usize,
}

impl Fabrication {
    /// Count what the files hold; see [`ReadBack`].
    pub fn read_back(&self) -> ReadBack {
        let text = |suffix: &str| {
            self.files
                .iter()
                .find(|f| f.name.ends_with(suffix))
                .map_or("", |f| f.contents.as_str())
        };
        let flashes = |t: &str| t.lines().filter(|l| l.starts_with('X') && l.ends_with("D03*")).count();
        let holes = |t: &str| t.lines().filter(|l| l.starts_with('X')).count();
        let rows = |t: &str| t.lines().count().saturating_sub(1);
        let outline_mm = profile_dimensions(text("-Edge_Cuts.gm1"));
        ReadBack {
            top_flashes: flashes(text("-F_Cu.gtl")),
            bottom_flashes: flashes(text("-B_Cu.gbl")),
            plated_holes: holes(text("-PTH.drl")),
            unplated_holes: holes(text("-NPTH.drl")),
            outline_mm,
            placements: rows(text("-pos.csv")),
            bom_lines: rows(text("-bom.csv")),
        }
    }
}

/// Read the reconstructed line and arc extrema of our profile Gerber. Gerber
/// X/Y and I/J are nanometres and positive Y is up.
fn profile_dimensions(text: &str) -> (f64, f64) {
    use std::f64::consts::{FRAC_PI_2, PI, TAU};

    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut include = |(x, y): (f64, f64)| {
        min = (min.0.min(x), min.1.min(y));
        max = (max.0.max(x), max.1.max(y));
    };
    let mut cursor: Option<(f64, f64)> = None;
    let mut direction = 0.;
    for line in text.lines() {
        match line {
            "G01*" => direction = 0.,
            "G02*" => direction = -1.,
            "G03*" => direction = 1.,
            _ => {}
        }
        let Some((x, rest)) = line.strip_prefix('X').and_then(|l| l.split_once('Y')) else { continue };
        let y = rest.split(['I', 'D']).next().unwrap_or("");
        let (Ok(x), Ok(y)) = (x.parse::<i64>(), y.parse::<i64>()) else { continue };
        let end = (x as f64, y as f64);
        include(end);
        if direction != 0.
            && let Some(start) = cursor
            && let Some((i, rest)) = rest.split_once('I').and_then(|(_, offsets)| offsets.split_once('J'))
        {
            let j = rest.split('D').next().unwrap_or("");
            if let (Ok(i), Ok(j)) = (i.parse::<i64>(), j.parse::<i64>()) {
                let center = (start.0 + i as f64, start.1 + j as f64);
                let from = (start.1 - center.1).atan2(start.0 - center.0);
                let to = (end.1 - center.1).atan2(end.0 - center.0);
                let sweep = if start == end { TAU } else { (direction * (to - from)).rem_euclid(TAU) };
                let radius = (i as f64).hypot(j as f64);
                for (angle, (dx, dy)) in [(0., (1., 0.)), (FRAC_PI_2, (0., 1.)), (PI, (-1., 0.)), (-FRAC_PI_2, (0., -1.))] {
                    if (direction * (angle - from)).rem_euclid(TAU) <= sweep {
                        include((center.0 + radius * dx, center.1 + radius * dy));
                    }
                }
            }
        }
        cursor = Some(end);
    }
    if min.0 <= max.0 {
        ((max.0 - min.0) / 1e6, (max.1 - min.1) / 1e6)
    } else {
        (0., 0.)
    }
}

fn left_out(component: &crate::Component, unfitted: Unfitted) -> bool {
    unfitted == Unfitted::LeftOut && component.fitting.do_not_populate
}

fn one_line(text: &str) -> String {
    text.split(char::is_control).map(str::trim).filter(|t| !t.is_empty()).collect::<Vec<_>>().join(" ")
}

/// A sort key that orders the digits in a reference by value: `R2` before `R10`.
pub(crate) fn natural(text: &str) -> Vec<(String, u64)> {
    let mut key = vec![];
    let mut letters = String::new();
    let mut digits = String::new();
    for c in text.chars() {
        if c.is_ascii_digit() {
            digits.push(c);
        } else {
            if !digits.is_empty() {
                key.push((std::mem::take(&mut letters), digits.parse().unwrap_or(u64::MAX)));
                digits.clear();
            }
            letters.push(c);
        }
    }
    key.push((letters, digits.parse().unwrap_or(0)));
    key
}

/// What each file in the bundle is, for the person placing the order.
fn readme(document: &Document, files: &[FabricationFile], warnings: &[String]) -> String {
    let board = &document.board;
    let (min, max) = board.outline_bounds();
    let mut out = String::from("Fabrication files\n=================\n\n");
    let _ = writeln!(
        out,
        "Board: {} copper layer(s), outline {} x {} mm.",
        board.layer_count,
        millimetres(i64::from(max.x) - i64::from(min.x)),
        millimetres(i64::from(max.y) - i64::from(min.y)),
    );
    out.push_str(
        "Units are millimetres. Every file shares one origin, the lower-left corner of the\n\
         board outline, with Y up. All layers are viewed from the top.\n\n",
    );
    if let Some(stackup) = &board.stackup {
        let layers = stackup.layers();
        let mm = |nm: u64| nm as f64 / 1e6;
        let _ = writeln!(out, "Physical stack (front to back), {:.6} mm finished.", mm(stackup.finished_nm()));
        let _ = writeln!(out, "  F.Mask {:.6} mm", mm(layers.mask_nm[0]));
        for (index, foil) in layers.copper_nm.iter().enumerate() {
            let name = layer_name(index as u8, board.layer_count);
            let _ = writeln!(out, "  {name} {:.6} mm", mm(*foil));
            if let Some(dielectric) = layers.dielectric.get(index) {
                use crate::board::stackup::DielectricKind;
                let kind = match dielectric.kind {
                    DielectricKind::Core => "Core",
                    DielectricKind::Prepreg => "Prepreg",
                };
                let _ = write!(out, "  {kind} {:.6} mm", mm(dielectric.thickness_nm));
                if let Some(material) = &dielectric.material { let _ = write!(out, ", {material}"); }
                if let Some(value) = dielectric.epsilon_r { let _ = write!(out, ", epsilon_r {value}"); }
                if let Some(value) = dielectric.loss_tangent { let _ = write!(out, ", loss tangent {value}"); }
                out.push('\n');
            }
        }
        let _ = writeln!(out, "  B.Mask {:.6} mm\n", mm(layers.mask_nm[1]));
    }
    // What a board house asks for with the order, and no film says.
    let settings = &board.stackup_settings;
    match &settings.copper_finish {
        Some(finish) => { let _ = writeln!(out, "Surface finish: {finish}."); }
        None => out.push_str("Surface finish: not set in the design. Name the one you want when you order.\n"),
    }
    use crate::board::stackup::EdgeConnector;
    for (set, line) in [
        (settings.edge_plating, "Board edge: plated."),
        (settings.castellated_pads, "Castellated pads: yes, plated half holes on the board edge."),
        (settings.edge_connector == EdgeConnector::Yes, "Edge connector: yes."),
        (settings.edge_connector == EdgeConnector::Bevelled, "Edge connector: yes, bevelled."),
        (settings.dielectric_constraints, "Impedance: controlled."),
    ] {
        if set {
            let _ = writeln!(out, "{line}");
        }
    }
    out.push('\n');
    let defaults = board.rules.via_protection;
    if !defaults.is_unspecified() || board.vias.iter().any(|via| !via.protection.is_unspecified()) {
        let origin = Origin::new(board);
        let _ = writeln!(out, "Via treatments for the board fabricator (same origin as drills):");
        for via in board.all_vias() {
            let treatment = via.protection.with_defaults(defaults);
            if treatment.is_unspecified() {
                continue;
            }
            let (x, y) = origin.point(via.at);
            let _ = write!(out, "  Via at {}, {} mm", millimetres(x / 1000), millimetres(y / 1000));
            for (name, value) in [("fill", treatment.filling), ("cap", treatment.capping)] {
                if let Some(enabled) = value {
                    let _ = write!(out, ", {name}: {}", if enabled { "yes" } else { "no" });
                }
            }
            out.push('\n');
        }
        out.push('\n');
    }
    for file in files {
        let (_, suffix) = file.name.rsplit_once('-').unwrap_or(("", &file.name));
        let what = match suffix.split('.').next().unwrap_or("") {
            "F_Cu" => "Gerber X2, top copper".to_owned(),
            "B_Cu" => "Gerber X2, bottom copper".to_owned(),
            inner if inner.starts_with("In") && inner.ends_with("_Cu") => {
                format!("Gerber X2, inner copper layer {}", &inner[2..inner.len() - 3])
            }
            "F_Mask" => "Gerber X2, top solder mask (negative: flashes are openings)".into(),
            "B_Mask" => "Gerber X2, bottom solder mask (negative: flashes are openings)".into(),
            "F_Paste" => "Gerber X2, top paste stencil".into(),
            "B_Paste" => "Gerber X2, bottom paste stencil".into(),
            "F_Silkscreen" => "Gerber X2, top silkscreen (legend)".into(),
            "B_Silkscreen" => "Gerber X2, bottom silkscreen (legend)".into(),
            "Edge_Cuts" => "Gerber X2, board outline (profile)".into(),
            "PTH" => "Excellon, plated holes (vias and component holes)".into(),
            span if span.starts_with("Blind_") || span.starts_with("Buried_") => {
                let mut parts = span.split('_');
                let kind = parts.next().unwrap_or("").to_lowercase();
                let (a, b) = (parts.next().unwrap_or("?"), parts.next().unwrap_or("?"));
                format!("Excellon, {kind} vias drilled between copper layers {a} and {b}")
            }
            "NPTH" => "Excellon, non-plated holes".into(),
            "pos" => "pick and place (centroid), JLCPCB CPL columns".into(),
            "bom" => {
                let has_fields = file.contents.lines().next().is_some_and(|h| h.split(',').any(|c| !["Comment", "Designator", "Footprint", "Quantity", "DNP"].contains(&c)));
                let by = if has_fields { "one line per value, footprint and set of part numbers and fields" } else { "grouped by value and footprint" };
                format!("bill of materials, JLCPCB BOM columns, {by}")
            },
            _ => continue,
        };
        let _ = writeln!(out, "{:<32} {what}", file.name);
    }
    out.push_str(
        "\nPick and place: Mid X / Mid Y are each footprint's origin. Rotation is degrees\n\
         counter-clockwise seen from the top; a bottom part's is its mirrored footprint's,\n\
         also seen from the top, with no assembler-specific correction.\n",
    );
    if !warnings.is_empty() {
        out.push_str("\nWarnings:\n");
        for warning in warnings {
            let _ = writeln!(out, "- {warning}");
        }
    }
    out
}

/// Maps board micrometres (Y down) to output nanometres (Y up) from the outline's
/// lower-left corner. Nanometres keep half-micrometre pad centres exact.
struct Origin {
    left: i64,
    bottom: i64,
}
impl Origin {
    fn new(board: &Board) -> Self {
        let (min, max) = board.outline_bounds();
        Self {
            left: i64::from(min.x),
            bottom: i64::from(max.y),
        }
    }
    fn point(&self, p: Point) -> (i64, i64) {
        (
            (i64::from(p.x) - self.left) * 1000,
            (self.bottom - i64::from(p.y)) * 1000,
        )
    }
    fn offset_nm(&self) -> [f64; 2] { [self.left as f64 * 1000., self.bottom as f64 * 1000.] }
    /// Midpoint of two board points.
    fn middle(&self, a: Point, b: Point) -> (i64, i64) {
        (
            (i64::from(a.x) + i64::from(b.x) - 2 * self.left) * 500,
            (2 * self.bottom - i64::from(a.y) - i64::from(b.y)) * 500,
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Aperture {
    Circle(i32),
    Rect(i32, i32),
    Obround(i32, i32),
}

/// One Gerber image. Apertures are collected while drawing and written ahead of
/// the drawing commands when the file is finished.
#[derive(Default)]
struct Gerber {
    apertures: Vec<(Aperture, Option<&'static str>)>,
    current: Option<usize>,
    body: String,
}
impl Gerber {
    fn select(&mut self, aperture: Aperture, function: Option<&'static str>) {
        let key = (aperture, function);
        let index = match self.apertures.iter().position(|a| *a == key) {
            Some(index) => index,
            None => {
                self.apertures.push(key);
                self.apertures.len() - 1
            }
        };
        if self.current != Some(index) {
            self.current = Some(index);
            let _ = writeln!(self.body, "D{}*", index + 10);
        }
    }
    fn flash(&mut self, (x, y): (i64, i64)) {
        let _ = writeln!(self.body, "X{x}Y{y}D03*");
    }
    fn stroke(&mut self, points: impl IntoIterator<Item = (i64, i64)>) {
        for (i, (x, y)) in points.into_iter().enumerate() {
            let operation = if i == 0 { "D02" } else { "D01" };
            let _ = writeln!(self.body, "X{x}Y{y}{operation}*");
        }
    }
    fn circular(&mut self, (x, y): (i64, i64), (ex, ey): (i64, i64), (cx, cy): (i64, i64), clockwise: bool) {
        let mode = if clockwise { "G02" } else { "G03" };
        let _ = writeln!(self.body, "{mode}*\nX{ex}Y{ey}I{}J{}D01*\nG01*", cx - x, cy - y);
    }

    fn analytic_contour(&mut self, segments: impl IntoIterator<Item = crate::board::profile::ProfileSegment>, origin: [f64; 2]) -> Result<(), String> {
        use crate::board::profile::ProfileSegment;

        let point = |[x, y]: [f64; 2]| -> Result<(i64, i64), String> {
            let x = (x - origin[0]).round();
            let y = (origin[1] - y).round();
            if x.abs() >= 1e10 || y.abs() >= 1e10 || !x.is_finite() || !y.is_finite() {
                return Err("the profile exceeds the Gerber coordinate format".into());
            }
            Ok((x as i64, y as i64))
        };
        let mut start = None;
        let mut previous = None;
        for (index, segment) in segments.into_iter().enumerate() {
            let (a, b) = match segment {
                ProfileSegment::Line { start, end } | ProfileSegment::Arc { start, end, .. } => (point(start)?, point(end)?),
            };
            if index == 0 {
                self.stroke([a]);
                start = Some(a);
            } else if previous != Some(a) {
                return Err(format!("profile edge {} fails to meet the previous edge at Gerber coordinate precision", index + 1));
            }
            previous = Some(b);
            if let ProfileSegment::Arc { center, sweep, .. } = segment {
                let c = point(center)?;
                let radial = |(x, y): (i64, i64)| ((x - c.0) as f64, (y - c.1) as f64);
                let (ax, ay) = radial(a);
                let (bx, by) = radial(b);
                let radius = ax.hypot(ay);
                let direction = -sweep.signum();
                let written_sweep = (direction * (ax * by - ay * bx).atan2(ax * bx + ay * by)).rem_euclid(std::f64::consts::TAU);
                // Rounding start, end and centre to the Gerber grid can change
                // each radius by at most two coordinate units. Also check the
                // sweep so a tiny arc cannot turn into almost a full circle.
                if a == b || radius == 0. || (radius - bx.hypot(by)).abs() > 2.
                    || (written_sweep - sweep.abs()).abs() * radius > 4.
                {
                    return Err(format!("profile edge {} cannot retain its circular sweep at Gerber coordinate precision", index + 1));
                }
                self.circular(a, b, c, direction < 0.);
            } else {
                if a == b { return Err(format!("profile edge {} is too short at Gerber coordinate precision", index + 1)); }
                let _ = writeln!(self.body, "X{}Y{}D01*", b.0, b.1);
            }
        }
        if start != previous { return Err("profile does not close at Gerber coordinate precision".into()); }
        Ok(())
    }
    /// Draw a copper-style shape grown by `grow` on every side.
    fn shape(&mut self, origin: &Origin, shape: Shape, grow: i32, function: Option<&'static str>) {
        // Grown first, so a negative margin shrinks the shape to at least a
        // point instead of writing a negative aperture.
        let (shape, grow) = (shape.grown(grow), 0);
        match shape {
            // A polygon is a region; its rounding, the polygon swept by a disc,
            // is that region with every edge stroked by a round aperture of the
            // disc, which the film draws exactly.
            Shape::Polygon { points, radius } => {
                if let Some(function) = function {
                    let _ = writeln!(self.body, "%TA.AperFunction,{function}*%");
                }
                self.body.push_str("G36*\n");
                self.stroke(points.iter().chain(points.first()).map(|p| origin.point(*p)));
                self.body.push_str("G37*\n");
                if function.is_some() {
                    self.body.push_str("%TD*%\n");
                }
                if radius > 0 {
                    self.select(Aperture::Circle(2 * radius), function);
                    self.stroke(points.iter().chain(points.first()).map(|p| origin.point(*p)));
                }
            }
            // No standard aperture is a rounded rectangle: drawn as a region of
            // four straights and four EXACT quarter arcs (G02, multi-quadrant
            // G75 is set in the header), so the film carries the copper the
            // clearance and connectivity checks measured, not a facetted inside.
            Shape::RoundRect { min, max, radius } => {
                if let Some(function) = function {
                    let _ = writeln!(self.body, "%TA.AperFunction,{function}*%");
                }
                let (lo, hi) = (
                    Point::new(min.x + radius, min.y + radius),
                    Point::new(max.x - radius, max.y - radius),
                );
                // Board y points down, so this walk (down the right side, then
                // left along the bottom) is clockwise on the film.
                let walk = [
                    (Point::new(max.x, hi.y), Point::new(hi.x, max.y), hi),
                    (Point::new(lo.x, max.y), Point::new(min.x, hi.y), Point::new(lo.x, hi.y)),
                    (Point::new(min.x, lo.y), Point::new(lo.x, min.y), lo),
                    (Point::new(hi.x, min.y), Point::new(max.x, lo.y), Point::new(hi.x, lo.y)),
                ];
                let (x, y) = origin.point(Point::new(max.x, lo.y));
                let _ = writeln!(self.body, "G36*\nX{x}Y{y}D02*");
                for (line_end, arc_end, centre) in walk {
                    let (x, y) = origin.point(line_end);
                    let _ = writeln!(self.body, "X{x}Y{y}D01*");
                    self.circular((x, y), origin.point(arc_end), origin.point(centre), true);
                }
                self.body.push_str("G37*\n");
                if function.is_some() {
                    self.body.push_str("%TD*%\n");
                }
            }
            Shape::Rect { min, max } => {
                self.select(
                    Aperture::Rect(max.x - min.x + 2 * grow, max.y - min.y + 2 * grow),
                    function,
                );
                self.flash(origin.middle(min, max));
            }
            Shape::Capsule { a, b, radius } => {
                let diameter = 2 * (radius + grow);
                if a == b {
                    self.select(Aperture::Circle(diameter), function);
                    self.flash(origin.point(a));
                } else if a.x == b.x || a.y == b.y {
                    let (dx, dy) = (a.x.abs_diff(b.x) as i32, a.y.abs_diff(b.y) as i32);
                    self.select(Aperture::Obround(dx + diameter, dy + diameter), function);
                    self.flash(origin.middle(a, b));
                } else {
                    self.select(Aperture::Circle(diameter), function);
                    self.stroke([origin.point(a), origin.point(b)]);
                }
            }
        }
    }
    fn finish(self, file_function: &str, polarity: &str) -> String {
        let mut out = String::new();
        let _ = writeln!(
            out,
            "%TF.GenerationSoftware,eCAD,Schematic and PCB Studio,{}*%",
            env!("CARGO_PKG_VERSION")
        );
        out.push_str("%TF.SameCoordinates,Original*%\n");
        let _ = writeln!(out, "%TF.FileFunction,{file_function}*%");
        let _ = writeln!(out, "%TF.FilePolarity,{polarity}*%");
        out.push_str("%FSLAX46Y46*%\n%MOMM*%\n%LPD*%\nG01*\nG75*\n");
        for (index, (aperture, function)) in self.apertures.iter().enumerate() {
            if let Some(function) = function {
                let _ = writeln!(out, "%TA.AperFunction,{function}*%");
            }
            let template = match *aperture {
                Aperture::Circle(d) => format!("C,{}", millimetres(d)),
                Aperture::Rect(w, h) => format!("R,{}X{}", millimetres(w), millimetres(h)),
                Aperture::Obround(w, h) => format!("O,{}X{}", millimetres(w), millimetres(h)),
            };
            let _ = writeln!(out, "%ADD{}{template}*%", index + 10);
            if function.is_some() {
                out.push_str("%TD*%\n");
            }
        }
        out.push_str(&self.body);
        out.push_str("M02*\n");
        out
    }
}

fn millimetres(um: impl Into<i64>) -> String {
    let um = um.into();
    let sign = if um < 0 { "-" } else { "" };
    format!("{sign}{}.{:03}", um.abs() / 1000, um.abs() % 1000)
}

fn copper(board: &Board, origin: &Origin, layer: u8) -> Result<Gerber, String> {
    let mut gerber = Gerber::default();
    // Zones first, as G36/G37 regions, each piece's holes joined to its outside by
    // cut-ins (`zones::fractured`): the layer stays all dark polarity, so nothing
    // drawn after a zone can be cleared by it. Each region carries the X2 function
    // and net of its zone.
    for zone in board.zones.iter().filter(|z| z.layer == layer && !z.fill.is_empty()) {
        let _ = writeln!(gerber.body, "%TA.AperFunction,Conductor*%");
        let _ = writeln!(gerber.body, "%TO.N,{}*%", zone.net.replace(['*', '%', ','], "_"));
        for piece in &zone.fill {
            gerber.body.push_str("G36*\n");
            if let Some(contour) = piece.analytic_cut_ins()? {
                gerber.analytic_contour(contour, origin.offset_nm())?;
            } else {
                let ring = crate::board::zones::fractured(piece);
                gerber.stroke(ring.iter().chain(ring.first()).map(|p| origin.point(*p)));
            }
            gerber.body.push_str("G37*\n");
        }
        gerber.body.push_str("%TD*%\n");
    }
    for placement in &board.placements {
        for pad in &placement.footprint.pads {
            let (from, to) = placement.pad_layers(pad, board.layer_count);
            if !(from..=to).contains(&layer) || !pad.has_copper_on(layer, board.layer_count) {
                continue;
            }
            let function = match (pad.drill, pad.plated) {
                (None, _) => "SMDPad,CuDef",
                (Some(_), true) => "ComponentPad",
                (Some(_), false) => "WasherPad",
            };
            gerber.shape(origin, placement.pad_shape(pad), 0, Some(function));
        }
    }
    for track in board.tracks.iter().filter(|t| t.layer == layer) {
        gerber.select(Aperture::Circle(track.width), Some("Conductor"));
        gerber.stroke(track.points.iter().map(|p| origin.point(*p)));
    }
    // A via's pad is on every layer it joins, and only those; a pad's own
    // vias are through vias.
    for via in board.all_vias().iter().filter(|v| {
        let (from, to) = v.layers(board.layer_count);
        (from..=to).contains(&layer)
    }) {
        gerber.shape(
            origin,
            Shape::circle(via.at, via.diameter / 2),
            0,
            Some("ViaPad"),
        );
    }
    let side = if layer == 0 { GraphicLayer::FrontCopper } else { GraphicLayer::BackCopper };
    if layer == 0 || layer + 1 == board.layer_count {
        for drawn in board.placements.iter().flat_map(|p| p.drawing_on(side)) {
            ink(&mut gerber, origin, &drawn);
        }
    }
    Ok(gerber)
}

/// Openings over pads on one side: every pad whose copper reaches that side,
/// unless the pad is set to stay covered there, grown by the pad's own mask
/// margin or else the board's. Vias stay covered (tented) unless the board's
/// rules say otherwise, when each via's ring opens on both sides.
fn mask(board: &Board, origin: &Origin, top: bool) -> Gerber {
    let mut gerber = Gerber::default();
    for (shape, grow, _) in mask_openings(board, top) {
        gerber.shape(origin, shape, grow, None);
    }
    // What is drawn on the mask opens it as drawn: KiCad 9 and 10 expand it by
    // no margin.
    let layer = if top { GraphicLayer::FrontMask } else { GraphicLayer::BackMask };
    for drawn in board.drawing_on(layer).into_iter().chain(board.placements.iter().flat_map(|p| p.drawing_on(layer))) {
        ink(&mut gerber, origin, &drawn);
    }
    gerber
}

/// What a solder mask opening uncovers: a board via by its index, a via a pad
/// carries, a pad, or copper a footprint draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Opening {
    Via(usize),
    PadVia { placement: usize, pad: usize },
    Pad { placement: usize, pad: usize },
    Drawing { placement: usize, graphic: usize },
}

/// The solder mask openings on one side, in the order the mask film draws
/// them: each shape, the margin it is grown by, and what it uncovers.
pub(crate) fn mask_openings(board: &Board, top: bool) -> Vec<(Shape, i32, Opening)> {
    let mut openings = vec![];
    if !board.rules.tent_vias {
        // Only on a side the via reaches: a blind via opens on its outer side,
        // a buried one on neither.
        let last = board.layer_count - 1;
        for (index, via) in board.vias.iter().enumerate() {
            let (from, to) = via.layers(board.layer_count);
            if if top { from == 0 } else { to == last } {
                openings.push((Shape::circle(via.at, via.diameter / 2), board.rules.mask_expansion, Opening::Via(index)));
            }
        }
    }
    // A pad's vias open on the side away from the pad unless tented there; on
    // the pad's own side its opening exposes them.
    for (p, placement) in board.placements.iter().enumerate() {
        for (index, pad) in placement.footprint.pads.iter().enumerate() {
            let Some(grid) = pad.vias else { continue };
            let (layer, _) = placement.pad_layers(pad, board.layer_count);
            if !grid.tented && (layer == 0) != top {
                for via in placement.pad_vias(index) {
                    openings.push((
                        Shape::circle(via.at, via.diameter / 2),
                        board.rules.mask_expansion,
                        Opening::PadVia { placement: p, pad: index },
                    ));
                }
            }
        }
    }
    for (p, placement) in board.placements.iter().enumerate() {
        for (index, pad) in placement.footprint.pads.iter().enumerate() {
            if pad_mask_open(board, placement, pad, top) {
                openings.push((
                    placement.pad_shape(pad),
                    pad.layers.mask_margin.unwrap_or(board.rules.mask_expansion),
                    Opening::Pad { placement: p, pad: index },
                ));
            }
        }
    }
    let side = if top { GraphicLayer::FrontCopper } else { GraphicLayer::BackCopper };
    for (p, placement) in board.placements.iter().enumerate() {
        for (graphic, drawn) in placement.copper_drawings().filter(|(_, d)| d.layer == side) {
            let Some(mask) = drawn.mask else { continue };
            let margin = mask.margin.unwrap_or(board.rules.mask_expansion);
            openings.extend(drawn.shapes().into_iter().map(|shape| (shape, margin, Opening::Drawing { placement: p, graphic })));
        }
    }
    openings
}

/// The solder mask openings footprints and the board draw on one side, pads
/// apart: what is on the mask as drawn, then drawn copper left open, grown by
/// its margin.
pub fn drawn_mask_openings(board: &Board, top: bool) -> Vec<Shape> {
    let (mask, copper) = if top { (GraphicLayer::FrontMask, GraphicLayer::FrontCopper) } else { (GraphicLayer::BackMask, GraphicLayer::BackCopper) };
    let parts = |layer| board.placements.iter().flat_map(move |p| p.drawing_on(layer));
    let drawn = board.drawing_on(mask).into_iter().chain(parts(mask)).flat_map(|d| d.shapes());
    let open = parts(copper).filter_map(|d| Some((d.shapes(), d.mask?.margin.unwrap_or(board.rules.mask_expansion))));
    drawn.chain(open.flat_map(|(shapes, margin)| shapes.into_iter().map(move |s| s.grown(margin)))).collect()
}

/// Whether `pad` of `placement` gets a solder mask opening on the board's top
/// (`top`) or bottom: its copper faces that side and it is not covered there.
pub fn pad_mask_open(board: &Board, placement: &Placement, pad: &crate::board::Pad, top: bool) -> bool {
    let side = if top { 0 } else { board.layer_count - 1 };
    let (from, to) = placement.pad_layers(pad, board.layer_count);
    // A one-layer board's bottom is layer 0 too: only a drilled pad reaches it.
    let reaches = ((from..=to).contains(&side) && (top || side != 0)) || (!top && pad.drill.is_some());
    reaches && !covered(pad, placement.front_faces(top))
}
fn covered(pad: &crate::board::Pad, front: bool) -> bool {
    if front { pad.layers.cover_front } else { pad.layers.cover_back }
}

/// Stencil apertures for surface-mount pads on one side, grown by each pad's
/// paste margin (0 unless set; negative shrinks the aperture), then what is
/// drawn on that side's paste, as drawn: KiCad 9 and 10 grow it by no margin.
fn paste(board: &Board, origin: &Origin, top: bool) -> Gerber {
    let last = board.layer_count - 1;
    let mut gerber = Gerber::default();
    for placement in &board.placements {
        // Every pad's paste, then the openings that have no copper under them.
        let apertures = placement.footprint.apertures.iter().map(|aperture| &aperture.pad);
        for pad in placement
            .footprint
            .pads
            .iter()
            .filter(|p| p.drill.is_none() && !p.layers.no_paste)
            .chain(apertures)
        {
            let (layer, _) = placement.pad_layers(pad, board.layer_count);
            if (top && layer == 0) || (!top && last != 0 && layer == last) {
                for shape in placement.pad_paste(pad) {
                    gerber.shape(origin, shape, 0, None);
                }
            }
        }
    }
    let layer = if top { GraphicLayer::FrontPaste } else { GraphicLayer::BackPaste };
    for drawn in board.drawing_on(layer).into_iter().chain(board.placements.iter().flat_map(|p| p.drawing_on(layer))) {
        ink(&mut gerber, origin, &drawn);
    }
    gerber
}

/// Footprint outlines, reference designators and shown values for parts on
/// one side.
fn legend(
    document: &Document,
    origin: &Origin,
    top: bool,
    unsupported: &mut BTreeSet<char>,
) -> Gerber {
    let mut gerber = Gerber::default();
    let layer = if top { GraphicLayer::FrontSilk } else { GraphicLayer::BackSilk };
    // What is drawn on the board itself, then each part's own.
    for drawn in document.board.drawing_on(layer) {
        ink(&mut gerber, origin, &drawn);
    }
    for placement in &document.board.placements {
        // Every drawn item on this side's silkscreen, the part's own `silk`
        // lines among them: a filled shape is a region, outlined by its pen.
        for drawn in placement.drawing_on(layer) {
            ink(&mut gerber, origin, &drawn);
        }
        let Some(component) = document
            .components
            .iter()
            .find(|c| c.id == placement.component)
        else {
            continue;
        };
        // Its reference, and its value when the placement shows it, where
        // each is printed, then the footprint's own texts and the other fields it shows.
        let texts = placement.text_inks(&component.reference, &component.value, unsupported);
        let fields = [
            placement.reference_ink(&component.reference, unsupported),
            placement.value_ink(&component.value, unsupported),
        ];
        let texts = texts.into_iter().map(|(_, on, width, strokes)| (on, width, strokes));
        for (on, width, strokes) in fields.into_iter().flatten().chain(texts) {
            if on == layer {
                for stroke in strokes {
                    gerber.select(Aperture::Circle(width), None);
                    gerber.stroke(stroke.iter().map(|p| origin.point(*p)));
                }
            }
        }
    }
    gerber
}

/// One drawn item's centre lines on a legend film: a filled shape is a region
/// (with no pen, the region alone), outlined by its pen. A filled circle is
/// one round flash as wide as the circle and its pen, the ink KiCad plots.
fn ink(gerber: &mut Gerber, origin: &Origin, drawn: &crate::board::Drawn) {
    let crate::board::Drawn { width, filled, ref strokes, disc, .. } = *drawn;
    if let Some((centre, radius)) = disc {
        gerber.select(Aperture::Circle(2 * radius + width), None);
        gerber.flash(origin.point(centre));
        return;
    }
    for line in strokes {
        gerber.select(Aperture::Circle(width.max(1)), None);
        if filled && line.len() >= 4 {
            gerber.body.push_str("G36*\n");
            gerber.stroke(line.iter().map(|p| origin.point(*p)));
            gerber.body.push_str("G37*\n");
        }
        if width > 0 {
            gerber.stroke(line.iter().map(|p| origin.point(*p)));
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Hole {
    Via,
    Component,
}
/// Drill hits grouped by (diameter, kind), in output coordinates.
/// Holes by (tool diameter, kind): each a hit, or a slot routed from its first
/// point to its second (equal for a round hole).
type Drills = BTreeMap<(i32, Hole), Vec<((i64, i64), (i64, i64))>>;

/// Plated through holes, unplated holes, and the blind and buried vias by
/// their (top, bottom) copper layers.
fn drills(board: &Board, origin: &Origin) -> (Drills, Drills, BTreeMap<(u8, u8), Drills>) {
    let (mut plated, mut unplated) = (Drills::new(), Drills::new());
    let mut spans: BTreeMap<(u8, u8), Drills> = BTreeMap::new();
    for via in &board.all_vias() {
        let at = origin.point(via.at);
        let target = match via.kind(board.layer_count) {
            crate::board::ViaKind::Through => &mut plated,
            _ => spans.entry(via.layers(board.layer_count)).or_default(),
        };
        target.entry((via.drill, Hole::Via)).or_default().push((at, at));
    }
    for placement in &board.placements {
        for pad in &placement.footprint.pads {
            // A round hole is a capsule with its two centres together; a slot's
            // tool is its width, routed between the two.
            if let (Some(Shape::Capsule { a, b, radius }), Some(hole)) = (placement.pad_hole(pad), pad.hole_size()) {
                let target = if pad.plated { &mut plated } else { &mut unplated };
                // A round hole's tool is its drill, as always; a slot's is the width
                // of the capsule every other check measures, so the drill file, the
                // STEP and the ring agree to the micrometre.
                let tool = if a == b { hole.x.min(hole.y) } else { 2 * radius };
                target
                    .entry((tool, Hole::Component))
                    .or_default()
                    .push((origin.point(a), origin.point(b)));
            }
        }
    }
    (plated, unplated, spans)
}

/// Excellon drill file in the XNC subset, with decimal millimetre coordinates.
fn excellon(holes: &Drills, file_function: &str, plating: &str) -> String {
    let mut out = String::from("M48\n");
    let _ = writeln!(out, "; DRILL file {{eCAD {}}}", env!("CARGO_PKG_VERSION"));
    out.push_str("; FORMAT={-:-/ absolute / metric / decimal}\n");
    let _ = writeln!(
        out,
        "; #@! TF.GenerationSoftware,eCAD,Schematic and PCB Studio,{}",
        env!("CARGO_PKG_VERSION")
    );
    let _ = writeln!(out, "; #@! TF.FileFunction,{file_function}");
    out.push_str("FMAT,2\nMETRIC\n");
    for (tool, (diameter, kind)) in holes.keys().enumerate() {
        let kind = match kind {
            Hole::Via => "ViaDrill",
            Hole::Component => "ComponentDrill",
        };
        let _ = writeln!(out, "; #@! TA.AperFunction,{plating},{kind}");
        let _ = writeln!(out, "T{}C{}", tool + 1, millimetres(*diameter));
    }
    // Absolute coordinates are the XNC default; readers reject G90 after the header.
    out.push_str("%\nG05\n");
    for (tool, hits) in holes.values().enumerate() {
        let _ = writeln!(out, "T{}", tool + 1);
        // Output coordinates are nanometres; drill files use micrometre precision.
        let at = |(x, y): (i64, i64)| {
            format!("X{}Y{}", millimetres(x.div_euclid(1000)), millimetres(y.div_euclid(1000)))
        };
        for (a, b) in hits {
            if a == b {
                let _ = writeln!(out, "{}", at(*a));
            } else {
                // A slot: the tool routed from one end centre to the other.
                let _ = writeln!(out, "{}G85{}", at(*a), at(*b));
            }
        }
    }
    out.push_str("M30\n");
    out
}

/// Bitwise CRC-32 (IEEE), as used by zip.
pub fn crc32(bytes: &[u8]) -> u32 {
    let mut crc = u32::MAX;
    for &byte in bytes {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            crc = if crc & 1 == 1 {
                (crc >> 1) ^ 0xEDB8_8320
            } else {
                crc >> 1
            };
        }
    }
    !crc
}

/// A zip archive with stored (uncompressed) entries and a fixed 1980-01-01
/// timestamp, so identical inputs give identical archives.
pub fn zip<'a>(entries: impl IntoIterator<Item = (&'a str, &'a [u8])>) -> Vec<u8> {
    const DOS_DATE: u16 = (1 << 5) | 1;
    let mut out = vec![];
    let mut directory = vec![];
    let mut count: u16 = 0;
    let push16 = |v: &mut Vec<u8>, x: u16| v.extend_from_slice(&x.to_le_bytes());
    let push32 = |v: &mut Vec<u8>, x: u32| v.extend_from_slice(&x.to_le_bytes());
    for (name, data) in entries {
        let offset = out.len() as u32;
        let (crc, size, name_len) = (crc32(data), data.len() as u32, name.len() as u16);
        for (record, signature) in [(&mut out, 0x0403_4b50), (&mut directory, 0x0201_4b50)] {
            push32(record, signature);
            if signature == 0x0201_4b50 {
                push16(record, 20); // made by
            }
            push16(record, 10); // needed to extract
            push16(record, 0); // flags
            push16(record, 0); // stored
            push16(record, 0); // time
            push16(record, DOS_DATE);
            push32(record, crc);
            push32(record, size);
            push32(record, size);
            push16(record, name_len);
            push16(record, 0); // extra
            if signature == 0x0201_4b50 {
                push16(record, 0); // comment
                push16(record, 0); // disk
                push16(record, 0); // internal attributes
                push32(record, 0); // external attributes
                push32(record, offset);
            }
            record.extend_from_slice(name.as_bytes());
        }
        out.extend_from_slice(data);
        count += 1;
    }
    let (start, length) = (out.len() as u32, directory.len() as u32);
    out.extend_from_slice(&directory);
    push32(&mut out, 0x0605_4b50);
    push16(&mut out, 0);
    push16(&mut out, 0);
    push16(&mut out, count);
    push16(&mut out, count);
    push32(&mut out, length);
    push32(&mut out, start);
    push16(&mut out, 0);
    out
}

/// The entries of a zip archive, name and stored size, read from its central
/// directory in archive order. Empty when `archive` is not a zip this module
/// could have written (no end record, or a directory that runs off the end).
pub fn zip_entries(archive: &[u8]) -> Vec<(String, usize)> {
    let u16_at = |i: usize| -> Option<usize> {
        Some(u16::from_le_bytes(archive.get(i..i + 2)?.try_into().ok()?) as usize)
    };
    let u32_at = |i: usize| -> Option<usize> {
        Some(u32::from_le_bytes(archive.get(i..i + 4)?.try_into().ok()?) as usize)
    };
    let read = || -> Option<Vec<(String, usize)>> {
        let end = archive.len().checked_sub(22)?;
        if u32_at(end)? != 0x0605_4b50 {
            return None;
        }
        let mut entry = u32_at(end + 16)?;
        let mut out = vec![];
        for _ in 0..u16_at(end + 10)? {
            if u32_at(entry)? != 0x0201_4b50 {
                return None;
            }
            let name_len = u16_at(entry + 28)?;
            let name = archive.get(entry + 46..entry + 46 + name_len)?;
            out.push((String::from_utf8_lossy(name).into_owned(), u32_at(entry + 24)?));
            entry += 46 + name_len + u16_at(entry + 30)? + u16_at(entry + 32)?;
        }
        Some(out)
    };
    read().unwrap_or_default()
}

