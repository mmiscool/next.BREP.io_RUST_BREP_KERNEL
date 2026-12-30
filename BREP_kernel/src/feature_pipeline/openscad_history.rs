//! OpenSCAD import: the exact CSG tree of [`crate::openscad`] becomes a
//! feature history, never one baked solid.
//!
//! One feature per tree node, in tree order:
//! - each primitive becomes the matching primitive feature;
//! - each Boolean, and each module or `for` with several solids, becomes a
//!   Boolean feature;
//! - each transform becomes a transform feature;
//! - each extrusion becomes a sketch plus an extrude or revolve.
//!
//! Features are named from the module and call that made them
//! (`bolt 3 · cylinder 1`). A top-level numeric variable whose every use
//! is a plain parameter reference becomes a document expression. Anything
//! computed on it bakes it everywhere, and the report says so.
//!
//! What has no exact feature refuses the whole import by name and source
//! line. No partial history is written, and nothing is faceted.
//!
//! Transforms. Every OpenSCAD transform maps to one transform feature about
//! the origin: a translation, rotation or axis scale, a reflection being a
//! negative scale. A map with no such form (a sheared `multmatrix`) is two:
//! a rotation, then a rotation of an axis scale.
//!
//! Empty sets. A Boolean may come out empty when it runs (a difference of
//! equal cubes), which no import can foresee; OpenSCAD carries the empty set
//! on. So every Boolean and transform feature the import writes reads an
//! emptied operand as the empty set (`emptyOperands: "empty-set"`).
//!
//! 2D. A 2D subtree whose loops do not cross (a polygon with holes, a plate
//! with 100 holes, disjoint shapes) is one sketch with holes as inner loops.
//! Anything else is pushed down through the extrusion. Each 2D leaf is
//! extruded on its own, and the 2D Booleans become 3D Booleans. A subtracted
//! or intersecting operand is extruded past both caps, so the push-down adds
//! no coincident faces the model does not have.
//!
//! Flat programs. A program of 2D objects alone makes no solid: it becomes
//! one sketch on the XY plane, for the user to extrude. With no extrusion to
//! push through, outlines that cross are joined here, exactly.

use std::cell::{Cell, RefCell};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use serde_json::{json, Value};

#[path = "openscad_minkowski2.rs"]
mod minkowski2;

use super::openscad_mesh_flat::without_flat_triangles;
use super::{openscad_polyhedron, openscad_polyhedron_touch, Env};
use crate::openscad::{
    ellipse_arc_span, ellipse_point, neighbours_cross, offset_closed, principal_axes, swept_side, CsgKind, CsgNode, DrawingLoop, DrawingSegment, MeshFormat, Num, OffsetCorners, OffsetJoin, Provenance, TopVariable, Travel,
    TransformOp,
};
use crate::OpenScadEvaluation;

/// A refusal of the whole import: what could not map, and where.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenScadImportRefusal {
    /// The refusal class, e.g. `openscad_polygon_paths_cross`.
    pub class: &'static str,
    pub message: String,
    /// The user-module instantiations the node came from, outermost first.
    pub modules: Vec<String>,
    /// The source file (an origin from the evaluation's `files`) and line.
    pub file: String,
    pub line: u32,
}

/// A top-level variable written as a number because a use of it cannot follow
/// an expression.
#[derive(Clone, Debug, PartialEq)]
pub struct BakedVariable {
    pub name: String,
    pub value: f64,
    pub reason: &'static str,
}

/// A source file the import read: its origin and SHA-256, so a re-import can
/// replace exactly this history.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportedFile {
    pub origin: String,
    pub sha256: String,
}

/// The import: a history request's `expressions` and `features`, the name of
/// the solid (or, of a flat program, the sketch) it makes, and the report.
#[derive(Clone, Debug, PartialEq)]
pub struct OpenScadImport {
    pub expressions: String,
    pub features: Vec<Value>,
    /// The final solid's name; `None` when the program makes none.
    pub solid: Option<String>,
    /// The sketch a flat program (2D objects alone) makes, beside no solid;
    /// `None` for any other program, and for a flat one with no area.
    pub sketch: Option<String>,
    /// Further solids the program makes beside `solid`, kept apart from it:
    /// parts of a polyhedron that touch only along an edge or at a point
    /// (the kernel holds no body that meets itself there).
    pub separate: Vec<String>,
    pub baked: Vec<BakedVariable>,
    pub files: Vec<ImportedFile>,
    pub warnings: Vec<String>,
}

impl OpenScadImport {
    /// The history request the feature pipeline runs.
    pub fn request(&self) -> Value {
        json!({ "expressions": self.expressions, "configurator": {}, "features": self.features, "laterRule": super::later_features::LATER_RULE, "rimRule": super::rim_halves::RIM_RULE })
    }
}

/// Import options. `unit` scales the model (25.4 for a program in inches).
#[derive(Clone, Debug, PartialEq)]
pub struct OpenScadImportOptions {
    pub unit: f64,
}

impl Default for OpenScadImportOptions {
    fn default() -> Self {
        OpenScadImportOptions { unit: 1.0 }
    }
}

/// What an import is about to do, told to the observer of
/// [`openscad_history_observed`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OpenScadImportStep<'s> {
    /// Writes the feature of this name.
    Writing(&'s str),
    /// Works out outlines: shapes that overlap joined, a section or a shadow.
    Joining,
}

/// The class of the refusal an import ends in when its observer stopped it.
pub const OPENSCAD_IMPORT_STOPPED: &str = "openscad_import_stopped";

/// The observer as the mapping holds it: shared by every mapper of an import.
pub(super) trait ImportWatch {
    /// Tells the step; `false` once the import is to stop, and from then on.
    fn go(&self, step: OpenScadImportStep<'_>) -> bool;
    fn stopped(&self) -> bool;
}

struct Watch<F> {
    observe: RefCell<F>,
    stopped: Cell<bool>,
}

impl<F: FnMut(OpenScadImportStep<'_>) -> bool> ImportWatch for Watch<F> {
    fn go(&self, step: OpenScadImportStep<'_>) -> bool {
        if !self.stopped.get() && !(self.observe.borrow_mut())(step) {
            self.stopped.set(true);
        }
        !self.stopped.get()
    }

    fn stopped(&self) -> bool {
        self.stopped.get()
    }
}

/// Maps an evaluated program to a feature history. `sources` holds the bytes
/// of the files the evaluation read, by origin, for the import record.
pub fn openscad_history(
    evaluation: &OpenScadEvaluation,
    sources: &[(&str, &[u8])],
    options: &OpenScadImportOptions,
) -> Result<OpenScadImport, OpenScadImportRefusal> {
    openscad_history_observed(evaluation, sources, options, |_| true)
}

/// [`openscad_history`], telling `observe` each step before it is done. When
/// it answers `false` the import ends at that step, refused as
/// [`OPENSCAD_IMPORT_STOPPED`]; a Boolean under way runs to its end first.
pub fn openscad_history_observed(
    evaluation: &OpenScadEvaluation,
    sources: &[(&str, &[u8])],
    options: &OpenScadImportOptions,
    observe: impl FnMut(OpenScadImportStep<'_>) -> bool,
) -> Result<OpenScadImport, OpenScadImportRefusal> {
    let watch = Watch { observe: RefCell::new(observe), stopped: Cell::new(false) };
    let import = mapped_history(evaluation, sources, options, &watch);
    // Some paths take a failed step as a reason to try another way, so the
    // stop is read here, whatever they made of it.
    if watch.stopped() {
        return Err(OpenScadImportRefusal { class: OPENSCAD_IMPORT_STOPPED, message: "the import was stopped".to_string(), modules: Vec::new(), file: String::new(), line: 0 });
    }
    import
}

fn mapped_history(
    evaluation: &OpenScadEvaluation,
    sources: &[(&str, &[u8])],
    options: &OpenScadImportOptions,
    watch: &dyn ImportWatch,
) -> Result<OpenScadImport, OpenScadImportRefusal> {
    let root = evaluation.root.as_ref().map_err(|error| OpenScadImportRefusal {
        class: "openscad_evaluation",
        message: error.message.clone(),
        modules: Vec::new(),
        file: evaluation.files.get(error.file as usize).cloned().unwrap_or_default(),
        line: error.line,
    })?;
    if let (Some(read), true) = (evaluation.unread.first(), makes_object(root)) {
        return Err(OpenScadImportRefusal {
            class: "openscad_unread_value",
            message: read.text.clone(),
            modules: Vec::new(),
            file: evaluation.files.get(read.file as usize).cloned().unwrap_or_default(),
            line: read.line,
        });
    }
    let variables = Variables::new(&evaluation.variables);
    // Bake until stable: baking a variable only removes uses that need it.
    let mut baked: BTreeMap<String, &'static str> = variables.unqualified.clone();
    let mapped = loop {
        variables.bake_sources(&mut baked);
        let mut mapper = Mapper::new(&evaluation.files, &variables, &baked, watch);
        let made = if flat(root) { (None, mapper.flat_root(root, options)?) } else { (mapper.root(root, options)?, None) };
        if mapper.unexpressible.keys().all(|name| baked.contains_key(name)) {
            break (mapper, made);
        }
        for (name, reason) in mapper.unexpressible {
            baked.entry(name).or_insert(reason);
        }
    };
    let (mapper, (solid, sketch)) = mapped;
    let expressions = variables.source(&baked);
    // Every numeric variable written as a number, so editing an expression
    // never silently leaves part of the model at an old value.
    let baked = evaluation
        .variables
        .iter()
        .filter_map(|v| Some(BakedVariable { name: v.name.clone(), value: v.value?, reason: baked.get(&v.name)? }))
        .collect();
    let files = evaluation
        .files
        .iter()
        .filter_map(|origin| {
            let bytes = sources.iter().find(|(o, _)| o == origin)?.1;
            Some(ImportedFile { origin: origin.clone(), sha256: sha256_hex(bytes) })
        })
        .collect();
    Ok(OpenScadImport { expressions, features: mapper.features, solid, sketch, separate: mapper.separate, baked, files, warnings: mapper.warnings })
}

// ===========================================================================
// Document expressions
// ===========================================================================

struct Variables<'a> {
    list: &'a [TopVariable],
    /// Variables that can never be expressions, with the reason.
    unqualified: BTreeMap<String, &'static str>,
}

impl<'a> Variables<'a> {
    fn new(list: &'a [TopVariable]) -> Self {
        let mut unqualified = BTreeMap::new();
        for v in list {
            let reason = if v.value.is_none() {
                Some("not a number")
            } else if v.computed_use {
                Some("used in a computation")
            } else if !is_expression_name(&v.name) {
                Some("its name is not a document expression name")
            } else {
                None
            };
            if let Some(reason) = reason {
                unqualified.insert(v.name.clone(), reason);
            }
        }
        Variables { list, unqualified }
    }

    fn value(&self, name: &str) -> Option<f64> {
        self.list.iter().find(|v| v.name == name).and_then(|v| v.value)
    }

    /// A variable that one written as a number is worked out from is written as
    /// a number too: edited, it would leave that one at its old value.
    fn bake_sources(&self, baked: &mut BTreeMap<String, &'static str>) {
        for v in self.list.iter().rev().filter(|v| v.value.is_some()) {
            if !baked.contains_key(&v.name) {
                continue;
            }
            for word in v.expression.split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')) {
                if word != v.name && self.value(word).is_some() {
                    baked.entry(word.to_string()).or_insert("another variable written as a number is worked out from it");
                }
            }
        }
    }

    /// The expressions source: every variable that stays an expression, as its
    /// defining expression when the document's expression language reads it to
    /// the same value, else as its value.
    fn source(&self, baked: &BTreeMap<String, &'static str>) -> String {
        let mut source = String::new();
        for v in self.list {
            let Some(value) = v.value else { continue };
            if baked.contains_key(&v.name) {
                continue;
            }
            let defined = format!("{source}{} = {};\n", v.name, v.expression);
            let same = Env::build(&defined, &json!({})).ok().and_then(|env| env.get(&v.name)).is_some_and(|got| same_number(got, value));
            if same {
                source = defined;
            } else {
                source.push_str(&format!("{} = {};\n", v.name, number_text(value)));
            }
        }
        source
    }
}

/// A name the document's expressions accept and do not reserve.
fn is_expression_name(name: &str) -> bool {
    let mut chars = name.chars();
    let first_ok = chars.next().is_some_and(|c| c.is_ascii_alphabetic() || c == '_');
    first_ok
        && name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
        && !matches!(name, "resolution" | "configurator" | "Math")
}

fn same_number(a: f64, b: f64) -> bool {
    a == b || (a - b).abs() <= 1e-12 * a.abs().max(b.abs())
}

/// A number as expression text that reads back to the same value.
fn number_text(v: f64) -> String {
    let text = format!("{v:?}");
    if text.starts_with('-') {
        format!("({text})")
    } else {
        text
    }
}

// ===========================================================================
// The mapper
// ===========================================================================

type Matrix = [[f64; 4]; 4];

const IDENTITY: Matrix = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

/// A parameter value: a number, or an expression over document expressions
/// together with its value.
#[derive(Clone, Debug)]
struct Term {
    value: f64,
    text: Option<String>,
}

impl Term {
    fn number(value: f64) -> Term {
        Term { value, text: None }
    }

    fn json(&self) -> Value {
        match &self.text {
            Some(text) => Value::String(text.clone()),
            None => json!(self.value),
        }
    }

    /// `k * self + c`, kept as an expression when self is one.
    fn affine(&self, k: f64, c: f64) -> Term {
        let value = k * self.value + c;
        let text = self.text.as_ref().map(|t| {
            let scaled = if k == 1.0 {
                t.clone()
            } else if k == -1.0 {
                format!("-({t})")
            } else {
                format!("{k:?} * ({t})")
            };
            if c == 0.0 {
                scaled
            } else {
                format!("{scaled} + {}", number_text(c))
            }
        });
        Term { value, text }
    }
}

struct Mapper<'a> {
    files: &'a [String],
    variables: &'a Variables<'a>,
    baked: &'a BTreeMap<String, &'static str>,
    features: Vec<Value>,
    warnings: Vec<String>,
    /// Variables a use could not express, with the reason.
    unexpressible: BTreeMap<String, &'static str>,
    /// Variables written by name into a parameter.
    referenced: BTreeSet<String>,
    ids: BTreeSet<String>,
    module_count: HashMap<String, usize>,
    call_count: HashMap<(String, String), usize>,
    /// The module instantiations being mapped, as id prefixes.
    prefix: Vec<String>,
    colour: Option<String>,
    /// The program is 3D (its first object is): a 2D shape where solids
    /// are joined is then left out, as the reference program does.
    three_d: bool,
    /// The program's only object, when it has one (reached through groups
    /// and unions alone): its touching parts may stand as separate solids.
    alone: Option<*const CsgNode>,
    /// Solids kept apart from the final one (see `OpenScadImport::separate`).
    separate: Vec<String>,
    /// How many flattened children have been left out so far.
    flattened: usize,
    /// Whether the node is an operand of a hull or a Minkowski sum, which
    /// takes the corners of a polyhedron without thickness too.
    corners_count: bool,
    /// Who is told each step, and may stop the import.
    watch: &'a dyn ImportWatch,
    /// Whether the features are for a join alone, and never written.
    scratch: bool,
}

/// 3D children mapped apart from the history (see `Mapper::apart`).
struct Apart {
    features: Vec<Value>,
    solid: String,
    baked: BTreeMap<String, &'static str>,
}

/// How a 2D subtree is extruded.
#[derive(Clone)]
struct Extrusion {
    kind: ExtrusionKind,
    /// Where the sketch's origin stands.
    origin: [f64; 3],
}

#[derive(Clone)]
enum ExtrusionKind {
    Linear { height: Term, center: bool },
    /// `left`: the profile lies at x < 0.
    Rotate { angle: Term, left: bool },
}

#[derive(Clone, Copy, Debug)]
struct Trs {
    position: [f64; 3],
    /// Rotation matrix columns.
    rotation: [[f64; 3]; 3],
    scale: [f64; 3],
}

impl<'a> Mapper<'a> {
    fn new(files: &'a [String], variables: &'a Variables<'a>, baked: &'a BTreeMap<String, &'static str>, watch: &'a dyn ImportWatch) -> Self {
        Mapper {
            files,
            variables,
            baked,
            watch,
            scratch: false,
            features: Vec::new(),
            warnings: Vec::new(),
            unexpressible: BTreeMap::new(),
            referenced: BTreeSet::new(),
            ids: BTreeSet::new(),
            module_count: HashMap::new(),
            call_count: HashMap::new(),
            prefix: Vec::new(),
            colour: None,
            three_d: false,
            alone: None,
            flattened: 0,
            corners_count: false,
            separate: Vec::new(),
        }
    }

    /// Refuses once the import is to stop.
    fn go_on(&self, node: &CsgNode) -> Result<(), OpenScadImportRefusal> {
        if self.watch.stopped() { Err(self.refuse(OPENSCAD_IMPORT_STOPPED, node, "the import was stopped")) } else { Ok(()) }
    }

    fn refuse(&self, class: &'static str, node: &CsgNode, message: impl Into<String>) -> OpenScadImportRefusal {
        refusal(self.files, class, &node.origin, message)
    }

    // -- parameters ---------------------------------------------------------

    /// A parameter: the variable's name when it plainly is one that stays an
    /// expression, else the number.
    fn term(&mut self, n: &Num) -> Term {
        match &n.reference {
            Some(name) if !self.baked.contains_key(name) && self.variables.value(name).is_some() => {
                self.referenced.insert(name.clone());
                Term { value: n.value / n.factor, text: Some(name.clone()) }.affine(n.factor, 0.0)
            }
            _ => Term::number(n.value),
        }
    }

    /// A use the mapping computes on in a way no expression follows: the
    /// variable is baked everywhere.
    fn computed(&mut self, n: &Num, reason: &'static str) -> f64 {
        if let Some(name) = &n.reference {
            self.unexpressible.entry(name.clone()).or_insert(reason);
        }
        n.value
    }

    /// `node` makes nothing at the values its numbers have now: no feature
    /// follows the variables in it.
    fn nothing_made(&mut self, node: &CsgNode) {
        for n in node.kind.numbers() {
            self.computed(n, "it makes nothing at its value here");
        }
        for child in &node.children {
            self.nothing_made(child);
        }
    }

    // -- names --------------------------------------------------------------

    fn id_for(&mut self, call: &str) -> String {
        let path = self.prefix.join(" · ");
        let n = self.call_count.entry((path.clone(), call.to_string())).or_insert(0);
        *n += 1;
        let id = if path.is_empty() { format!("{call} {n}") } else { format!("{path} · {call} {n}") };
        self.unique(id)
    }

    fn unique(&mut self, id: String) -> String {
        let mut candidate = id.clone();
        let mut k = 2;
        while !self.ids.insert(candidate.clone()) {
            candidate = format!("{id} ({k})");
            k += 1;
        }
        candidate
    }

    fn push(&mut self, feature_type: &str, id: &str, mut params: Value, persistent: Value) {
        self.watch.go(if self.scratch { OpenScadImportStep::Joining } else { OpenScadImportStep::Writing(id) });
        params["id"] = json!(id);
        self.features.push(json!({ "type": feature_type, "inputParams": params, "persistentData": persistent }));
    }

    fn with_colour(&self, mut params: Value) -> Value {
        if let Some(colour) = &self.colour {
            params["colour"] = json!(colour);
        }
        params
    }

    // -- the tree -----------------------------------------------------------

    fn root(&mut self, root: &CsgNode, options: &OpenScadImportOptions) -> Result<Option<String>, OpenScadImportRefusal> {
        self.three_d = first_dimension(root) == Some(3);
        self.alone = only_object(root).map(|n| n as *const CsgNode);
        let solids = self.children(root)?;
        let solid = self.union_of(solids, "model");
        let Some(solid) = solid else { return Ok(None) };
        if options.unit == 1.0 {
            return Ok(Some(solid));
        }
        let id = self.unique("units".to_string());
        let u = options.unit;
        self.push(
            "XFORM",
            &id,
            json!({ "solids": std::iter::once(&solid).chain(&self.separate).collect::<Vec<_>>(), "pivot": "ORIGIN", "copy": false,
                    "transform": { "position": [0, 0, 0], "rotationEuler": [0, 0, 0], "scale": [u, u, u] } }),
            json!({}),
        );
        Ok(Some(solid))
    }

    /// The sketch of a flat program, its name; `None` when it has no area.
    /// Outlines that lie apart, or inside one another as one shape's holes,
    /// are kept as they are (a single one with its expressions); any others
    /// are joined here, and every variable they use is written as a number.
    /// Only shapes near one another are joined, so a long text with one
    /// overlap costs that overlap.
    fn flat_root(&mut self, root: &CsgNode, options: &OpenScadImportOptions) -> Result<Option<String>, OpenScadImportRefusal> {
        const COMPUTED: &str = "a flat program's shapes that overlap, touch or cut one another are joined at import";
        let at = [[options.unit, 0.0, 0.0], [0.0, options.unit, 0.0]];
        let Some(shape) = self.shapes2_union(root, &at)? else { return Ok(None) };
        let groups: Vec<(Shape2, Option<Vec<Loop2>>)> = shape.groups_apart().into_iter().map(|group| { let loops = group.single_sketch(); (group, loops) }).collect();
        let baked = if groups.iter().any(|(_, loops)| loops.is_none()) { self.bake_children2(root, &at, COMPUTED)? } else { BTreeMap::new() };
        let mut loops = Vec::new();
        for (group, plain) in groups {
            if let Some(plain) = plain {
                loops.extend(plain);
                continue;
            }
            let joined = self.flat_regions(root, &baked, &group).and_then(|regions| {
                let written = Written::of(&group);
                regions.into_iter().flatten().map(|l| Ok(Loop2 { curve: drawing_curve(&written.restored(l), &AFFINE2_IDENTITY)?, symbolic: None })).collect::<Result<Vec<_>, String>>()
            });
            loops.extend(joined.map_err(|why| self.refuse("openscad_flat_outline", root, format!("the program's shapes are not joined: {why}")))?);
        }
        if loops.is_empty() {
            return Ok(None);
        }
        let id = self.unique("sketch".to_string());
        self.sketch(&id, &loops, json!({ "origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1] }), false);
        Ok(Some(id))
    }

    /// A sketch feature `id` of `loops` on the plane `basis`, a revolve's
    /// `axis` in it when asked for: that line's id.
    fn sketch(&mut self, id: &str, loops: &[Loop2], basis: Value, axis: bool) -> Option<i64> {
        let mut writer = SketchWriter::default();
        let symbolic_ok = loops.len() == 1;
        for l in loops {
            writer.add(self, l, symbolic_ok);
        }
        let axis = axis.then(|| writer.axis());
        self.push("S", id, json!({}), json!({ "basis": basis, "sketch": writer.json() }));
        axis
    }

    /// A Boolean union feature of several solids, named `id`; the solid's name.
    fn union_of(&mut self, solids: Vec<String>, id: &str) -> Option<String> {
        let mut solids = solids.into_iter();
        let first = solids.next()?;
        let rest: Vec<String> = solids.collect();
        if rest.is_empty() {
            return Some(first);
        }
        let id = self.unique(id.to_string());
        self.boolean(&id, &first, "UNION", &rest);
        Some(first)
    }

    fn boolean(&mut self, id: &str, target: &str, operation: &str, tools: &[String]) {
        self.push(
            "B",
            id,
            json!({ "targetSolid": target, "resultName": "targetSolid", "emptyOperands": "empty-set",
                    "boolean": { "operation": operation, "targets": tools, "mergeCoplanarFaces": true } }),
            json!({}),
        );
    }

    /// Maps the children of `node`; the names of the solids they make.
    fn children(&mut self, node: &CsgNode) -> Result<Vec<String>, OpenScadImportRefusal> {
        let mut out = Vec::new();
        for child in &node.children {
            if let Some(solid) = self.node(child)? {
                out.push(solid);
            }
        }
        Ok(out)
    }

    /// The solids of `node`'s children, with groups and unions among them
    /// opened into their own parts, for a hull.
    fn hull_parts(&mut self, node: &CsgNode) -> Result<Vec<String>, OpenScadImportRefusal> {
        let mut out = Vec::new();
        for child in &node.children {
            let opens = matches!(child.kind, CsgKind::Group | CsgKind::Union) && !(self.three_d && first_dimension(child) == Some(2));
            if !opens {
                out.extend(self.node(child)?);
                continue;
            }
            match user_module(&child.origin.call) {
                Some(name) if matches!(child.kind, CsgKind::Group) => {
                    let n = self.module_count.entry(name.to_string()).or_insert(0);
                    *n += 1;
                    self.prefix.push(format!("{name} {n}"));
                    let parts = self.hull_parts(child);
                    self.prefix.pop();
                    out.extend(parts?);
                }
                _ => out.extend(self.hull_parts(child)?),
            }
        }
        Ok(out)
    }

    /// Maps one 3D node: its solid, or `None` for an empty set.
    fn node(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        self.go_on(node)?;
        let made = self.node_of(node)?;
        if made.is_none() {
            self.nothing_made(node);
        }
        Ok(made)
    }

    fn node_of(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        // OpenSCAD does not mix 2D and 3D: in a 3D program a 2D object (a
        // group is as its first child) is left out wherever it stands, an
        // operand that makes nothing (a difference loses nothing by it, an
        // intersection with it is empty).
        if self.three_d && first_dimension(node) == Some(2) {
            self.warnings.push(format!(
                "line {}: {} is 2D among 3D objects; left out (2D and 3D do not mix)",
                node.origin.line, node.origin.call
            ));
            return Ok(None);
        }
        match &node.kind {
            CsgKind::Group => {
                let module = user_module(&node.origin.call);
                if let Some(name) = module {
                    let n = self.module_count.entry(name.to_string()).or_insert(0);
                    *n += 1;
                    let label = format!("{name} {n}");
                    self.prefix.push(label);
                    let solids = self.children(node);
                    let label = self.prefix.join(" · ");
                    self.prefix.pop();
                    Ok(self.union_of(solids?, &label))
                } else {
                    let solids = self.children(node)?;
                    if solids.len() > 1 {
                        let id = self.id_for(&node.origin.call);
                        self.ids.remove(&id);
                        Ok(self.union_of(solids, &id))
                    } else {
                        Ok(solids.into_iter().next())
                    }
                }
            }
            // OpenSCAD leaves 3D objects under fill() as they are, with a
            // notice.
            CsgKind::Fill if first_dimension(node) == Some(3) => {
                self.warnings.push(format!("line {}: fill() of 3D objects leaves them as they are", node.origin.line));
                let solids = self.children(node)?;
                let id = self.id_for("fill");
                self.ids.remove(&id);
                Ok(self.union_of(solids, &id))
            }
            CsgKind::Render => {
                let solids = self.children(node)?;
                let id = self.id_for("render");
                self.ids.remove(&id);
                Ok(self.union_of(solids, &id))
            }
            CsgKind::Union | CsgKind::Difference | CsgKind::Intersection => self.boolean_node(node),
            CsgKind::Color { rgba } => {
                let saved = self.colour.clone();
                if let Some(rgba) = rgba {
                    self.colour = Some(hex_colour(rgba));
                    if rgba[3] < 1.0 {
                        self.warnings.push(format!(
                            "line {}: color alpha {} is not kept; the colour is opaque",
                            node.origin.line, rgba[3]
                        ));
                    }
                }
                let solids = self.children(node);
                self.colour = saved;
                let solids = solids?;
                if solids.len() > 1 {
                    let id = self.id_for("color");
                    self.ids.remove(&id);
                    Ok(self.union_of(solids, &id))
                } else {
                    Ok(solids.into_iter().next())
                }
            }
            CsgKind::Transform { op, matrix, params } => self.transform(node, *op, matrix, params),
            CsgKind::Resize { size, auto } => self.resize(node, *size, *auto),
            CsgKind::Cube { .. } | CsgKind::Sphere { .. } | CsgKind::Cylinder { .. } => self.primitive(node),
            CsgKind::Polyhedron { points, faces } => {
                if points.is_empty() || faces.is_empty() {
                    return Ok(None);
                }
                if points.iter().flatten().any(|c| !c.is_finite()) {
                    return Ok(self.dropped(node, "a corner is not a finite number"));
                }
                // One without thickness has no volume; only a hull or a
                // Minkowski sum makes something of its corners.
                if !self.corners_count && flat_corners(points, faces) {
                    return Ok(self.dropped(node, "its corners all lie in one plane"));
                }
                self.polyhedron(node, points, faces).map(Some)
            }
            CsgKind::LinearExtrude { .. } | CsgKind::RotateExtrude { .. } => self.extrude(node),
            CsgKind::Square { .. } | CsgKind::Circle { .. } | CsgKind::Polygon { .. } | CsgKind::Drawing { .. } | CsgKind::Text { .. } | CsgKind::Offset { .. } | CsgKind::Projection { .. } | CsgKind::Fill => {
                // 2D shapes are left out above; a fill() of no object makes nothing.
                Ok(None)
            }
            CsgKind::Import { format, file, data, center } => self.mesh_import(node, *format, file, data, *center).map(Some),
            CsgKind::Surface { file, heights, center } => match heights {
                Ok(heights) => self.surface(node, heights, *center).map(Some),
                Err(why) => Err(self.refuse("openscad_surface", node, format!("surface() of {file}: {why}"))),
            },
            // OpenSCAD leaves out an operand that makes nothing: with none
            // left, minkowski() and hull() make nothing, and a minkowski()
            // of one is that operand.
            CsgKind::Unbuilt { name, .. } if name == "minkowski" || name == "hull" => {
                if name == "hull" {
                    if let Some(id) = self.curved_hull3(node)? {
                        return Ok(Some(id));
                    }
                }
                // The hull of shapes joined is the hull of the shapes, so a
                // hull takes the parts of groups and unions as its operands
                // (balls among them stay balls).
                let before = self.flattened;
                let outside = std::mem::replace(&mut self.corners_count, true);
                let solids = if name == "hull" { self.hull_parts(node) } else { self.children(node) };
                self.corners_count = outside;
                let mut solids = solids?;
                self.refuse_flattened(node, before)?;
                match solids.len() {
                    0 => Ok(None),
                    1 if name == "minkowski" => Ok(solids.pop()),
                    // The hull or sum takes its first operand's name.
                    _ => {
                        let (feature, id) = if name == "hull" { ("HULL", self.id_for("hull")) } else { ("MINKOWSKI", self.id_for("minkowski")) };
                        self.push(feature, &id, json!({ "solids": solids, "emptyOperands": "empty-set" }), json!({}));
                        Ok(solids.into_iter().next())
                    }
                }
            }
            CsgKind::Unbuilt { name, .. } => {
                Err(self.refuse("openscad_unbuilt", node, format!("{name}() is not built yet")))
            }
        }
    }

    /// Refuses `node` when a flattened child was left out under it since
    /// `before`: its result is another one without that child.
    fn refuse_flattened(&self, node: &CsgNode, before: usize) -> Result<(), OpenScadImportRefusal> {
        if self.flattened == before {
            return Ok(());
        }
        Err(self.refuse(
            "openscad_transform_degenerate",
            node,
            format!("a transform flattens a child of {}, whose result needs that child", node.origin.call),
        ))
    }

    fn boolean_node(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        let id = self.id_for(&node.origin.call);
        let mut operands = Vec::new();
        for (k, child) in node.children.iter().enumerate() {
            let before = self.flattened;
            let operand = self.node(child)?;
            // An operand of flattened children alone: nothing is left to take
            // from, or to intersect with.
            if operand.is_none() && (matches!(node.kind, CsgKind::Intersection) || matches!(node.kind, CsgKind::Difference) && k == 0) {
                self.refuse_flattened(node, before)?;
            }
            operands.push(operand);
        }
        let operation = match node.kind {
            CsgKind::Union => "UNION",
            CsgKind::Difference => "SUBTRACT",
            _ => "INTERSECT",
        };
        let (target, tools): (Option<String>, Vec<String>) = match operation {
            "UNION" => {
                let mut solids = operands.into_iter().flatten();
                (solids.next(), solids.collect())
            }
            "SUBTRACT" => {
                let mut operands = operands.into_iter();
                (operands.next().flatten(), operands.flatten().collect())
            }
            _ => {
                if operands.iter().any(Option::is_none) {
                    return Ok(None);
                }
                let mut solids = operands.into_iter().flatten();
                (solids.next(), solids.collect())
            }
        };
        let Some(target) = target else { return Ok(None) };
        if !tools.is_empty() {
            self.boolean(&id, &target, operation, &tools);
        }
        Ok(Some(target))
    }

    // -- transforms ---------------------------------------------------------

    fn transform(
        &mut self,
        node: &CsgNode,
        op: TransformOp,
        matrix: &Matrix,
        params: &[Num],
    ) -> Result<Option<String>, OpenScadImportRefusal> {
        if matrix.iter().flatten().any(|v| !v.is_finite()) {
            return Ok(self.dropped(node, "the transform is not finite"));
        }
        if determinant3(matrix) == 0.0 {
            // No volume, in OpenSCAD too: joined to other objects or taken from
            // them it changes nothing. Where it would, the operation refuses it
            // (`refuse_flattened`).
            self.flattened += 1;
            return Ok(self.dropped(node, "it flattens its child, which then has no volume"));
        }
        let id = self.id_for(&node.origin.call);
        let solids = self.children(node)?;
        let Some(solid) = self.union_of(solids, &format!("{id} · union")) else { return Ok(None) };
        // Moving nothing at a variable's value now, it still follows it.
        let followed = |m: &Self, n: &Num| n.reference.as_ref().is_some_and(|name| !m.baked.contains_key(name));
        if matrix == &IDENTITY && !params.iter().any(|n| followed(self, n)) {
            return Ok(Some(solid));
        }
        let transform = match self.transform_param(op, matrix, params) {
            Some(transform) => transform,
            // A shear: turned, scaled along the axes, turned again.
            None => {
                let Some((turn, rest)) = sheared(matrix) else {
                    return Err(self.refuse("openscad_transform_not_trs", node, "the transform is too close to flat to be built"));
                };
                let first = self.unique(format!("{id} · turn"));
                self.push("XFORM", &first, json!({ "solids": [&solid], "pivot": "ORIGIN", "copy": false, "emptyOperands": "empty-set", "transform": trs_json(&turn) }), json!({}));
                trs_json(&rest)
            }
        };
        self.push("XFORM", &id, json!({ "solids": [solid], "pivot": "ORIGIN", "copy": false, "emptyOperands": "empty-set", "transform": transform }), json!({}));
        Ok(Some(solid))
    }

    /// `resize(newsize, auto)`: the child scaled about the origin so its box
    /// is `newsize` on each axis given (above zero); an axis not given keeps
    /// its size, or with `auto` takes the largest scale of the axes given.
    /// The child's box is read exactly from the tree where it can be (solids
    /// joined, moved, scaled); otherwise (a difference, an extrusion) from the
    /// child built here, exactly.
    fn resize(&mut self, node: &CsgNode, size: [f64; 3], auto: [bool; 3]) -> Result<Option<String>, OpenScadImportRefusal> {
        if node.children.is_empty() {
            return Ok(None);
        }
        let given: Vec<usize> = (0..3).filter(|&i| size[i] > 0.0).collect();
        let boxed = if given.is_empty() { Some(([0.0; 3], [0.0; 3])) } else { exact_box(node.children.iter(), &IDENTITY) };
        // A box the tree does not prove (a difference, an extrusion) is
        // measured on the child built here, exactly; its sizes are then
        // computed, so the variables it uses are written as numbers.
        let (lo, hi) = match boxed {
            Some(b) => b,
            None => {
                let children: Vec<&CsgNode> = node.children.iter().collect();
                let Some(apart) = self.apart(&children, "a resize() of a solid whose size the program does not give is computed at import")? else {
                    return Ok(None);
                };
                match self.apart_box(node, &apart).map_err(|why| self.refuse("openscad_resize", node, format!("resize(): {why}")))? {
                    Some(b) => b,
                    None => return Ok(None),
                }
            }
        };
        let scale = resize_scale(size, auto, lo, hi).unwrap_or_else(|| {
            // The reference leaves an object flat along a sized axis as it is.
            self.warnings.push(format!(
                "line {}: resize() of an object flat along a sized axis leaves it unchanged",
                node.origin.line
            ));
            [1.0; 3]
        });
        let id = self.id_for(&node.origin.call);
        let before = self.flattened;
        let solids = self.children(node)?;
        self.refuse_flattened(node, before)?;
        let Some(solid) = self.union_of(solids, &format!("{id} · union")) else { return Ok(None) };
        if scale == [1.0; 3] {
            return Ok(Some(solid));
        }
        let transform = json!({ "position": [0, 0, 0], "rotationEuler": [0, 0, 0], "scale": scale });
        self.push("XFORM", &id, json!({ "solids": [solid], "pivot": "ORIGIN", "copy": false, "emptyOperands": "empty-set", "transform": transform }), json!({}));
        Ok(Some(solid))
    }

    /// The transform feature's `transform` param for one OpenSCAD transform,
    /// keeping plain references where the op is the feature's own form.
    fn transform_param(&mut self, op: TransformOp, matrix: &Matrix, params: &[Num]) -> Option<Value> {
        let zero = || json!([0, 0, 0]);
        let one = || json!([1, 1, 1]);
        match op {
            TransformOp::Translate if params.len() == 3 => {
                let p: Vec<Value> = params.iter().map(|n| self.term(n).json()).collect();
                Some(json!({ "position": p, "rotationEuler": zero(), "scale": one() }))
            }
            TransformOp::Scale if params.len() == 3 => {
                let s: Vec<Value> = params.iter().map(|n| self.term(n).json()).collect();
                Some(json!({ "position": zero(), "rotationEuler": zero(), "scale": s }))
            }
            TransformOp::Rotate => {
                if let Some(euler) = self.single_axis_rotation(matrix, params) {
                    return Some(json!({ "position": zero(), "rotationEuler": euler, "scale": one() }));
                }
                for n in params {
                    self.computed(n, "a rotation about more than one axis");
                }
                let trs = decompose(matrix)?;
                Some(trs_json(&trs))
            }
            _ => {
                for n in params {
                    self.computed(n, "a transform the feature takes only as numbers");
                }
                let trs = decompose(matrix)?;
                Some(trs_json(&trs))
            }
        }
    }

    /// `rotationEuler` for a rotation about one coordinate axis, keeping its
    /// angle's reference.
    fn single_axis_rotation(&mut self, matrix: &Matrix, params: &[Num]) -> Option<Value> {
        let axis_of = |m: &Matrix| -> Option<usize> { (0..3).find(|&i| (0..3).all(|j| m[i][j] == if i == j { 1.0 } else { 0.0 } && m[j][i] == m[i][j])) };
        match params.len() {
            3 => {
                let moving: Vec<usize> = (0..3).filter(|&i| params[i].value != 0.0 || params[i].reference.is_some()).collect();
                if moving.len() != 1 {
                    return None;
                }
                let i = moving[0];
                let mut euler = vec![json!(0), json!(0), json!(0)];
                euler[i] = self.term(&params[i]).json();
                Some(Value::Array(euler))
            }
            1 => {
                // rotate(a, v) with v along a coordinate axis: the axis is the
                // one the matrix leaves fixed.
                let fixed = axis_of(matrix)?;
                // The sign of the rotation: compare with the angle's sine. At 0
                // or a half turn it says nothing, nor at 0 which axis it is, so
                // an angle that a variable gives is kept as its number.
                // The other two follow the axis in turn (y, then z, then x).
                let (a, b) = ((fixed + 1) % 3, (fixed + 2) % 3);
                let sine = matrix[b][a];
                if sine.abs() < 1e-12 && params[0].reference.is_some() {
                    return None;
                }
                let expected = params[0].value.to_radians().sin();
                let angle = self.term(&params[0]);
                let angle = if sine.abs() < 1e-12 || (sine > 0.0) == (expected > 0.0) {
                    angle
                } else {
                    angle.affine(-1.0, 0.0)
                };
                let mut euler = vec![json!(0), json!(0), json!(0)];
                euler[fixed] = angle.json();
                Some(Value::Array(euler))
            }
            _ => None,
        }
    }

    /// A polyhedron: OpenSCAD lists each face's corners clockwise seen from
    /// outside, the feature counter-clockwise, so every face is reversed.
    fn polyhedron(&mut self, node: &CsgNode, points: &[[f64; 3]], faces: &[Vec<usize>]) -> Result<String, OpenScadImportRefusal> {
        let id = self.id_for(&node.origin.call);
        // Import repair: the polyhedron is the file's own definition, and the
        // reference reads corners closer than the resolution as one point (a
        // face soup lists each face's own corners; two near corners meant as
        // one). When the faces do not close as given but do once such corners
        // are welded, they are welded, each weld named in a warning. Faces
        // that close as given keep their corners (a solid touching itself
        // lists the touching corners apart). An input repair before the
        // build, not a merge inside an operation.
        let r = corner_resolution(points);
        let (points, faces) = match welded_corners(points, faces, r) {
            Some((kept, welded, welds)) if !faces_close(faces) && faces_close(&welded) => {
                for w in &welds {
                    self.warnings.push(format!(
                        "line {}: polyhedron corner {} welded to corner {}, {:.3e} apart (within the resolution {:.3e})",
                        node.origin.line, w.from, w.to, w.distance, r
                    ));
                }
                (kept, welded)
            }
            _ => (points.to_vec(), faces.to_vec()),
        };
        let mut faces: Vec<Vec<usize>> = faces.iter().map(|f| f.iter().rev().copied().collect()).collect();
        // The reference program's own reading of faces listed loosely: a
        // corner repeated in a row is one corner, faces that run the wrong
        // way round on an otherwise closed shell are turned, and closed parts
        // apart or meeting in whole faces are separate solids joined. Each
        // repair is named, with the file's face number.
        // A face naming a corner past the points is the feature's to refuse
        // by name (polyhedron_index); nothing is repaired around it.
        if faces.iter().flatten().any(|&i| i >= points.len()) {
            self.push_polyhedron(&id, &points, &faces, &[]);
            return Ok(id);
        }
        let line = node.origin.line;
        let (repeats, dropped) = openscad_polyhedron::drop_repeated_corners(&mut faces);
        for repeat in &repeats {
            self.warnings.push(format!("line {line}: polyhedron face {} lists corner {} twice in a row; read once", repeat.face, repeat.corner));
        }
        for f in &dropped {
            self.warnings.push(format!("line {line}: polyhedron face {f} has fewer than three corners once repeats are read once; left out"));
        }
        let mut file: Vec<usize> = (0..faces.len() + dropped.len()).filter(|f| !dropped.contains(f)).collect();
        let bent = openscad_polyhedron::fan_bent_faces(&points, &mut faces, &mut file, r).map_err(|f| {
            self.refuse(
                "polyhedron_nonplanar_face",
                node,
                format!("polyhedron face {f} is not flat, and OpenSCAD's flat triangles of it (a fan from its least corner) run over one another"),
            )
        })?;
        for b in &bent {
            self.warnings.push(format!(
                "line {line}: polyhedron face {} is not flat; built as OpenSCAD builds it, {} flat pieces of a fan from corner {}",
                b.face, b.pieces, b.corner
            ));
        }
        for f in openscad_polyhedron::turn_wrong_way_faces(&points, &mut faces) {
            self.warnings.push(format!("line {line}: polyhedron face {} runs the wrong way round; turned", file[f]));
        }
        let mut points = points;
        if let Some(mended) = mended_polyhedron(&points, &faces, &file, r) {
            for f in &mended.flat {
                self.warnings.push(format!("line {line}: polyhedron face {f} has no area; left out"));
            }
            for (f, g) in &mended.cancelled {
                self.warnings.push(format!("line {line}: polyhedron faces {f} and {g} are one face listed both ways round; both left out"));
            }
            for (a, b, n) in &mended.touching {
                self.warnings.push(format!(
                    "line {line}: polyhedron touches itself along the edge from {a:?} to {b:?}, where {n} faces meet; the edge is listed once for each two of them"
                ));
            }
            (points, faces) = (mended.points, mended.faces);
        }
        // A linear_extrude drawn in to an edge or a point comes here as its faces.
        let what = if matches!(node.kind, CsgKind::LinearExtrude { .. }) { "linear_extrude" } else { "polyhedron" };
        let Some((parts, meet)) = openscad_polyhedron::separate_parts(&points, &faces, r) else {
            self.push_polyhedron(&id, &points, &faces, &[]);
            return Ok(id);
        };
        if meet == openscad_polyhedron::PartsMeet::Touch && self.alone == Some(node as *const CsgNode) {
            // Nothing else is joined to the parts: they stand as separate solids.
            let mut names = Vec::with_capacity(parts.len());
            for (k, part) in parts.iter().enumerate() {
                let part_id = if k == 0 { id.clone() } else { self.id_for(&node.origin.call) };
                self.push_polyhedron(&part_id, &part.points, &part.faces, &[]);
                names.push(part_id);
            }
            self.warnings.push(format!(
                "line {line}: {what} is {} parts touching only along an edge or at a point; kept as separate solids {}",
                parts.len(),
                names.iter().map(|n| format!("`{n}`")).collect::<Vec<_>>().join(", ")
            ));
            self.separate.extend(names.drain(1..));
            return Ok(id);
        }
        if meet == openscad_polyhedron::PartsMeet::Touch {
            // Among other objects they are one object: their union, one body
            // of several shells, tried here so that a union that fails is
            // refused by name and not by the Boolean feature.
            if !touching_parts_join(&parts) {
                return Err(self.refuse(
                    "polyhedron_parts_touch",
                    node,
                    format!("{what} is {} parts touching only along an edge or at a point, among other objects; they make no single solid", parts.len()),
                ));
            }
            self.warnings.push(format!("line {line}: {what} is {} parts touching only along an edge or at a point; joined by a union", parts.len()));
        } else {
            self.warnings.push(format!(
                "line {line}: {what} is {} separate solids (apart, or meeting over faces); joined by a union",
                parts.len()
            ));
        }
        let mut names = Vec::with_capacity(parts.len());
        for (k, part) in parts.iter().enumerate() {
            let part_id = if k == 0 { id.clone() } else { self.id_for(&node.origin.call) };
            self.push_polyhedron(&part_id, &part.points, &part.faces, &[]);
            names.push(part_id);
        }
        Ok(self.union_of(names, &format!("{id} union")).unwrap_or(id))
    }

    fn push_polyhedron(&mut self, id: &str, points: &[[f64; 3]], faces: &[Vec<usize>], holes: &[(usize, Vec<usize>)]) {
        let mut params = self.with_colour(json!({ "points": points, "faces": faces }));
        if !holes.is_empty() {
            params["holes"] = json!(holes);
        }
        params["transform"] = leaf_transform(false, &[Term::number(0.0), Term::number(0.0), Term::number(0.0)]);
        params["boolean"] = json!({ "targets": [], "operation": "NONE" });
        self.push("P.PH", id, params, json!({}));
    }

    /// `surface()`: an Import 3D Model feature holding the height map's
    /// solid, built from OpenSCAD's own facets of it.
    fn surface(&mut self, node: &CsgNode, heights: &crate::openscad::Heights, center: bool) -> Result<String, OpenScadImportRefusal> {
        let (points, triangles) = surface_mesh(heights, center);
        let positions: Vec<f64> = points.iter().flatten().copied().collect();
        let indices: Vec<u32> = triangles.iter().flatten().map(|&i| i as u32).collect();
        let solid = crate::mesh_to_faceted_brep(&positions, Some(&indices), 0.0).map_err(|e| self.refuse("openscad_surface", node, e.message))?;
        let id = self.id_for(&node.origin.call);
        let payload = crate::native_import_payload(&id, &[solid]).map_err(|e| self.refuse("openscad_surface", node, e))?;
        self.push("IMPORT3D", &id, json!({ "nativeBrep": payload }), json!({}));
        Ok(id)
    }

    /// `import()` of a mesh file: an Import 3D Model feature holding the
    /// mesh built as a faceted solid. The facets are the file's own, so this
    /// is the input as given, not an approximation.
    fn mesh_import(&mut self, node: &CsgNode, format: MeshFormat, file: &str, data: &[u8], center: bool) -> Result<String, OpenScadImportRefusal> {
        let refuse = |this: &Self, why: String| this.refuse("openscad_import_mesh", node, format!("{file}: {why}"));
        let (positions, indices) = match format {
            MeshFormat::Stl => crate::read_stl(data).map(|m| (m.positions, None)).map_err(|e| refuse(self, e))?,
            MeshFormat::Obj => {
                crate::read_obj(&String::from_utf8_lossy(data)).map(|m| (m.positions, Some(m.indices))).map_err(|e| refuse(self, e))?
            }
            MeshFormat::ThreeMf => crate::read_3mf(data).map(|m| (m.positions, Some(m.indices))).map_err(|e| refuse(self, e.to_string()))?,
            MeshFormat::Off => read_off(&String::from_utf8_lossy(data)).map(|(p, i)| (p, Some(i))).map_err(|e| refuse(self, e))?,
        };
        if positions.is_empty() {
            return Err(refuse(self, "the file holds no triangles".to_string()));
        }
        // `center`: the mesh's box centred on the origin.
        let positions = if center {
            let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
            for p in positions.chunks_exact(3) {
                for k in 0..3 {
                    lo[k] = lo[k].min(p[k]);
                    hi[k] = hi[k].max(p[k]);
                }
            }
            let mid: [f64; 3] = std::array::from_fn(|k| 0.5 * (lo[k] + hi[k]));
            positions.chunks_exact(3).flat_map(|p| [p[0] - mid[0], p[1] - mid[1], p[2] - mid[2]]).collect()
        } else {
            positions
        };
        let solid = match crate::mesh_to_faceted_brep(&positions, indices.as_deref(), 0.0) {
            Ok(solid) => solid,
            // As OpenSCAD's own solids, without the triangles of no area.
            Err(e) => {
                let Some(mesh) = without_flat_triangles(&positions, indices.as_deref()) else { return Err(refuse(self, e.message)) };
                let solid = crate::mesh_to_faceted_brep(&mesh.positions, Some(&mesh.indices), 0.0).map_err(|e| refuse(self, e.message))?;
                let left = if mesh.flat == 1 { "a triangle of no area is".to_string() } else { format!("{} triangles of no area are", mesh.flat) };
                self.warnings.push(format!("line {}: import of '{file}': {left} left out", node.origin.line));
                solid
            }
        };
        // A mesh whose open edges were capped with their own mirror (a lone
        // triangle, a sheet) holds no volume: it is not a solid.
        let volume = crate::solid_mass_properties(&solid).map(|p| p.volume).unwrap_or(0.0);
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in positions.chunks_exact(3) {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        }
        let diagonal = ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt();
        if !(volume > 1e-12 * diagonal.powi(3)) || solid.shells.iter().map(|s| s.faces.len()).sum::<usize>() < 4 {
            return Err(refuse(self, "the mesh encloses no volume; it is not a solid".to_string()));
        }
        let id = self.id_for(&node.origin.call);
        let payload = crate::native_import_payload(&id, &[solid]).map_err(|e| refuse(self, e))?;
        self.push("IMPORT3D", &id, json!({ "nativeBrep": payload }), json!({}));
        Ok(id)
    }

    /// A node the reference program leaves out with a warning (a non-finite
    /// size or transform): it makes nothing, and the import says so.
    fn dropped(&mut self, node: &CsgNode, why: &str) -> Option<String> {
        self.warnings.push(format!("line {}: {} makes nothing: {why}", node.origin.line, node.origin.call));
        None
    }

    // -- 3D primitives ------------------------------------------------------

    fn primitive(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        let call = node.origin.call.clone();
        // (feature type, params, the leaf's own placement from OpenSCAD's
        // primitive frame, as offsets that may follow expressions).
        let (feature_type, params, turn_up, offset): (&str, Value, bool, [Term; 3]) = match &node.kind {
            CsgKind::Cube { size, center } => {
                if size.iter().any(|n| !n.value.is_finite()) {
                    return Ok(self.dropped(node, "a size is not a finite number"));
                }
                if size.iter().any(|n| n.value <= 0.0) {
                    return Ok(None);
                }
                let s: Vec<Term> = size.iter().map(|n| self.term(n)).collect();
                let offset = if *center {
                    [s[0].affine(-0.5, 0.0), s[1].affine(-0.5, 0.0), s[2].affine(-0.5, 0.0)]
                } else {
                    [Term::number(0.0), Term::number(0.0), Term::number(0.0)]
                };
                ("P.CU", json!({ "sizeX": s[0].json(), "sizeY": s[1].json(), "sizeZ": s[2].json() }), false, offset)
            }
            CsgKind::Sphere { r, .. } => {
                if !r.value.is_finite() {
                    return Ok(self.dropped(node, "the radius is not a finite number"));
                }
                if r.value <= 0.0 {
                    return Ok(None);
                }
                let r = self.term(r);
                ("P.S", json!({ "radius": r.json() }), false, [Term::number(0.0), Term::number(0.0), Term::number(0.0)])
            }
            CsgKind::Cylinder { h, r1, r2, center, resolution } => {
                if [h, r1, r2].iter().any(|n| !n.value.is_finite()) {
                    return Ok(self.dropped(node, "a size is not a finite number"));
                }
                if h.value <= 0.0 || (r1.value <= 0.0 && r2.value <= 0.0) {
                    return Ok(None);
                }
                if r1.value < 0.0 || r2.value < 0.0 {
                    return Ok(self.dropped(node, "a cylinder radius is negative"));
                }
                if let Some(sides) = resolution.drawn_polygon(r1.value.max(r2.value)) {
                    for n in [h, r1, r2] {
                        self.computed(n, DRAWN_POLYGON);
                    }
                    let (points, faces) = drawn_prism(h.value, r1.value, r2.value, *center, sides);
                    let id = self.id_for(&call);
                    self.push_polyhedron(&id, &points, &faces, &[]);
                    return Ok(Some(id));
                }
                let height = self.term(h);
                let z = if *center { height.affine(-0.5, 0.0) } else { Term::number(0.0) };
                let params = if r1 == r2 {
                    json!({ "radius": self.term(r1).json(), "height": height.json() })
                } else {
                    json!({ "radiusBottom": self.term(r1).json(), "radiusTop": self.term(r2).json(), "height": height.json() })
                };
                let feature_type = if params.get("radius").is_some() { "P.CY" } else { "P.CO" };
                (feature_type, params, true, [Term::number(0.0), Term::number(0.0), z])
            }
            _ => unreachable!("primitive() is called for cube, sphere and cylinder"),
        };
        let id = self.id_for(&call);
        let mut params = self.with_colour(params);
        params["transform"] = leaf_transform(turn_up, &offset);
        params["boolean"] = json!({ "targets": [], "operation": "NONE" });
        self.push(feature_type, &id, params, json!({}));
        Ok(Some(id))
    }

    /// Marks the variables behind a derived term as baked.
    fn mark_text_unexpressible(&mut self, t: &Term, reason: &'static str) {
        if let Some(text) = &t.text {
            for name in self.referenced.clone() {
                if mentions(text, &name) {
                    self.unexpressible.entry(name.clone()).or_insert(reason);
                }
            }
        }
    }

    // -- extrusions ---------------------------------------------------------

    fn extrude(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        let kind = match &node.kind {
            CsgKind::LinearExtrude { height, center, twist, scale, .. } => {
                if height.value <= 0.0 {
                    return Ok(None);
                }
                if *twist != 0.0 {
                    return self.twisted_extrude(node);
                }
                if !(scale[0] > 0.0 && scale[1] > 0.0) {
                    let height = self.term(height);
                    return self.tapered_extrude(node, &height, *center, scale.map(|s| s.max(0.0)));
                }
                if *scale != [1.0, 1.0] {
                    let height = self.term(height);
                    return self.scaled_extrude(node, &height, *center, *scale);
                }
                ExtrusionKind::Linear { height: self.term(height), center: *center }
            }
            CsgKind::RotateExtrude { angle, .. } => {
                if angle.value == 0.0 {
                    return Ok(None);
                }
                // OpenSCAD turns once at most, and once for no number at all.
                if angle.value.abs() <= 360.0 {
                    ExtrusionKind::Rotate { angle: self.term(angle), left: false }
                } else {
                    self.computed(angle, "a rotate_extrude() past a full turn is one full turn");
                    ExtrusionKind::Rotate { angle: Term::number(360.0), left: false }
                }
            }
            _ => unreachable!("extrude() is called for the two extrusions"),
        };
        let mut extrusion = Extrusion { kind, origin: [0.0; 3] };
        let mut shapes = Vec::new();
        for child in &node.children {
            if let Some(shape) = self.shape2(child, &AFFINE2_IDENTITY)? {
                shapes.push(shape);
            }
        }
        let mut shape = match shapes.len() {
            0 => return Ok(None),
            1 => shapes.pop().unwrap(),
            _ => Shape2::Union(shapes),
        };
        // A profile lies on one side of the axis, either one, and turns from
        // where it stands.
        if matches!(extrusion.kind, ExtrusionKind::Rotate { .. }) && shape.crosses_axis() {
            // The range is the operands'; what a difference or an intersection
            // leaves of them may lie on one side.
            if shape.cuts() {
                const COMPUTED: &str = "a rotate_extrude() profile cut from shapes that reach across the axis is computed at import";
                let baked = self.bake_children2(node, &AFFINE2_IDENTITY, COMPUTED)?;
                let left = self
                    .flat_regions(node, &baked, &shape)
                    .and_then(|regions| regions_shape(&regions, &AFFINE2_IDENTITY))
                    .map_err(|why| self.refuse("openscad_revolve_axis", node, format!("the rotate_extrude profile is not found: {why}")))?;
                let Some(left) = left else { return Ok(None) };
                shape = left;
            }
            if shape.crosses_axis() {
                return Err(self.refuse(
                    "openscad_revolve_axis",
                    node,
                    "the rotate_extrude profile reaches across the axis (it has x < 0 and x > 0)",
                ));
            }
        }
        if let ExtrusionKind::Rotate { left, .. } = &mut extrusion.kind {
            let (lo, hi) = shape.x_range();
            *left = -lo > hi;
        }
        let id = self.id_for(&node.origin.call);
        if let ExtrusionKind::Rotate { angle, .. } = &extrusion.kind {
            if let Some(name) = self.torus(&id, &shape, angle) {
                return Ok(Some(name));
            }
        }
        if let Some(loops) = shape.single_sketch() {
            return Ok(Some(self.extruded_sketch(&id, &loops, &extrusion, 0)));
        }
        self.push_down(&id, &shape, &extrusion, 0, node)
    }

    /// A scaled linear_extrude: OpenSCAD carries every corner of the profile
    /// straight from its place at the bottom to its place scaled about the
    /// axis at the top (the slices only facet that), so each side is ruled
    /// between a bottom edge and its scaled copy. That is a two-section loft
    /// exactly: a sketch at the bottom, the profile scaled at the top.
    fn scaled_extrude(&mut self, node: &CsgNode, height: &Term, center: bool, scale: [f64; 2]) -> Result<Option<String>, OpenScadImportRefusal> {
        let mut shapes = Vec::new();
        for child in &node.children {
            if let Some(shape) = self.shape2(child, &AFFINE2_IDENTITY)? {
                shapes.push(shape);
            }
        }
        let shape = match shapes.len() {
            0 => return Ok(None),
            1 => shapes.pop().unwrap(),
            _ => Shape2::Union(shapes),
        };
        let Some(loops) = shape.single_sketch() else {
            return Err(self.refuse("openscad_extrude_scale", node, "a scaled linear_extrude of crossing 2D shapes is not lofted yet"));
        };
        if scale[0] != scale[1] && loops.iter().any(|l| matches!(&l.curve, Curve2::Path(g) if g.iter().any(|g| matches!(g, DrawingSegment::Arc { .. })))) {
            return Err(self.refuse("openscad_extrude_scale", node, "an unevenly scaled linear_extrude of a drawing's arcs is not lofted yet"));
        }
        if loops.iter().any(|l| matches!(&l.curve, Curve2::Path(g) if g.iter().any(|g| matches!(g, DrawingSegment::EllipseArc { .. })))) {
            return Err(self.refuse("openscad_extrude_scale", node, "a scaled linear_extrude of a drawing's elliptical arcs is not lofted yet"));
        }
        if loops.iter().any(|l| matches!(&l.curve, Curve2::Path(g) if g.iter().any(|g| matches!(g, DrawingSegment::Cubic { .. })))) {
            return Err(self.refuse("openscad_extrude_scale", node, "a scaled linear_extrude of a drawing's Bézier curves is not lofted yet"));
        }
        let id = self.id_for(&node.origin.call);
        let (bottom, top) = if center { (-0.5 * height.value, 0.5 * height.value) } else { (0.0, height.value) };
        // The sketches stand at numbers, so the height is written as one.
        self.mark_text_unexpressible(height, "a scaled extrusion's sketches stand at its height");
        let mut sections = Vec::with_capacity(2);
        for (k, (z, factor)) in [(bottom, [1.0, 1.0]), (top, scale)].into_iter().enumerate() {
            let sketch_id = self.unique(format!("{id} · sketch {}", k + 1));
            let mut writer = SketchWriter::default();
            let symbolic_ok = k == 0 && loops.len() == 1;
            for l in &loops {
                let l = if k == 0 { l.clone() } else { l.scaled(factor) };
                writer.add(self, &l, symbolic_ok);
            }
            let basis = json!({ "origin": [0, 0, z], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1] });
            self.push("S", &sketch_id, json!({}), json!({ "basis": basis, "sketch": writer.json() }));
            sections.push(sketch_id);
        }
        let mut params = self.with_colour(json!({ "profiles": sections }));
        params["boolean"] = json!({ "targets": [], "operation": "NONE" });
        self.push("LOFT", &id, params, json!({}));
        Ok(Some(id))
    }

    /// A linear_extrude scaled to nothing along an axis, or both: it ends in
    /// an edge or a point. A circle about the axis is a cone; straight sides
    /// that stay flat make a polyhedron ([`openscad_taper`]).
    fn tapered_extrude(&mut self, node: &CsgNode, height: &Term, center: bool, scale: [f64; 2]) -> Result<Option<String>, OpenScadImportRefusal> {
        let mut shapes = Vec::new();
        for child in &node.children {
            if let Some(shape) = self.shape2(child, &AFFINE2_IDENTITY)? {
                shapes.push(shape);
            }
        }
        let shape = match shapes.len() {
            0 => return Ok(None),
            1 => shapes.pop().unwrap(),
            _ => Shape2::Union(shapes),
        };
        let refused = |m: &Self, why: &str| Err(m.refuse("openscad_extrude_scale", node, format!("a linear_extrude scaled to nothing along an axis ends in an edge or a point, {why}")));
        let Some(loops) = shape.single_sketch() else {
            return refused(self, "which is not built from crossing 2D shapes yet");
        };
        if let ([Loop2 { curve: Curve2::Circle { center: [0.0, 0.0], radius }, symbolic }], [0.0, 0.0]) = (loops.as_slice(), scale) {
            let r = match symbolic {
                Some(Symbolic::Circle { r, x }) => {
                    if let Some(x) = x {
                        self.mark_text_unexpressible(x, "a cone about the axis stands on it");
                    }
                    r.clone()
                }
                _ => Term::number(*radius),
            };
            let z = if center { height.affine(-0.5, 0.0) } else { Term::number(0.0) };
            let mut params = self.with_colour(json!({ "radiusBottom": r.json(), "radiusTop": 0, "height": height.json() }));
            params["transform"] = leaf_transform(true, &[Term::number(0.0), Term::number(0.0), z]);
            params["boolean"] = json!({ "targets": [], "operation": "NONE" });
            let id = self.id_for(&node.origin.call);
            self.push("P.CO", &id, params, json!({}));
            return Ok(Some(id));
        }
        if (0..loops.len()).any(|i| (0..i).any(|j| relation(&loops[i], &loops[j]) != Relation::Disjoint)) {
            return refused(self, "where the walls of its holes would meet its own");
        }
        let Some(rings) = loops.iter().map(straight_ring).collect::<Option<Vec<_>>>() else {
            return refused(self, "which is built only for straight sides, or a circle about the axis");
        };
        let z = if center { [-0.5 * height.value, 0.5 * height.value] } else { [0.0, height.value] };
        let Some((points, faces)) = super::openscad_taper::tapered(&rings, z, scale) else {
            return refused(self, "and its sides are flat only where they run along that edge or across it");
        };
        self.mark_text_unexpressible(height, "an extrusion ending in an edge or a point stands at its corners");
        for l in &loops {
            SketchWriter::default().mark(self, l);
        }
        self.polyhedron(node, &points, &faces).map(Some)
    }

    /// A twisted linear_extrude with `slices` of 1 to
    /// [`openscad_twist::MOST_STEPS`]: OpenSCAD's own flat steps, exactly, a
    /// polyhedron for each outline of its section, its holes through it.
    fn twisted_extrude(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        use super::openscad_twist::{corners, cut_sides, Count, Pieces, Steps, MOST_STEPS};
        let CsgKind::LinearExtrude { height, center, twist, scale, slices, segments, resolution } = &node.kind else { unreachable!("called for a linear_extrude") };
        let refused = |m: &Self, why: &str| m.refuse("openscad_extrude_twist", node, format!("a twisted linear_extrude {why}"));
        let count = match slices.map(|n| n.trunc().max(1.0)) {
            Some(n) if n <= MOST_STEPS => n as usize,
            Some(_) => return Err(refused(self, "with more than 8 slices is meant as a smooth twist, which is not built yet")),
            None => return Err(refused(self, "without slices is a smooth twist, which is not built yet (slices of 1 to 8 are built as flat steps)")),
        };
        if !(scale[0] > 0.0 && scale[1] > 0.0) {
            return Err(refused(self, "scaled to nothing along an axis is not built yet"));
        }
        let Some(mut shape) = self.shapes2_union(node, &AFFINE2_IDENTITY)? else { return Ok(None) };
        let mut counted = match counted_from(node) {
            (Count::First, turned) if turned <= 0.0 => Count::Unknown,
            (count, _) => count,
        };
        let baked = self.bake_children2(node, &AFFINE2_IDENTITY, "a twisted linear_extrude's steps are computed at import")?;
        if shape.single_sketch().is_none() {
            let written = Written::of(&shape);
            let regions = self.flat_regions(node, &baked, &shape).map(|regions| regions.into_iter().map(|r| r.into_iter().map(|l| written.restored(l)).collect()).collect::<Vec<Vec<_>>>());
            let joined = regions.and_then(|regions| regions_shape(&regions, &AFFINE2_IDENTITY)).map_err(|why| refused(self, &format!("has shapes that are not joined: {why}")))?;
            let Some(joined) = joined else { return Ok(None) };
            shape = joined;
            if counted == Count::First {
                counted = Count::Unknown;
            }
        }
        let Some(loops) = shape.single_sketch() else {
            return Err(refused(self, "of shapes that touch at a point is not built yet"));
        };
        let height = self.term(height);
        self.mark_text_unexpressible(&height, "a twisted extrusion stands at its corners");
        let z = if *center { [-0.5 * height.value, 0.5 * height.value] } else { [0.0, height.value] };
        let steps = Steps { z, twist: *twist, scale: *scale, count };
        let pieces = Pieces::of(*segments, resolution.fn_, resolution.fs, resolution.fa);
        // OpenSCAD goes round a hole clockwise to cut its sides; the steps
        // take every outline counter-clockwise.
        let depth: Vec<usize> = (0..loops.len()).map(|i| (0..loops.len()).filter(|&j| j != i && loops[j].contains(loops[i].sample())).count()).collect();
        let mut rings = Vec::with_capacity(loops.len());
        for (l, depth) in loops.iter().zip(&depth) {
            let ring = straight_ring(l).ok_or_else(|| refused(self, "of a round outline is not built as flat steps (give its circles an $fn of at most 8)"))?;
            let mut ring = corners(&ring);
            if (area2(&ring) > 0.0) == (depth % 2 == 1) {
                ring.reverse();
            }
            let mut ring = cut_sides(&ring, &steps.lengths(&ring), pieces, counted).map_err(|why| refused(self, &format!("is not built: {why}")))?;
            if depth % 2 == 1 {
                ring.reverse();
            }
            rings.push(ring);
        }
        if steps.cross(&rings) {
            return Err(refused(self, "turns so far in one of its steps that it runs through itself; more slices turn less in each"));
        }
        self.warnings.push(format!(
            "line {}: linear_extrude is twisted in {count} flat step{} as slices asks, its outline{} cut into {} pieces",
            node.origin.line,
            if count == 1 { "" } else { "s" },
            if rings.len() == 1 { "" } else { "s" },
            rings.iter().map(|r| r.len().to_string()).collect::<Vec<_>>().join(", ")
        ));
        let mut solids = Vec::new();
        for i in (0..loops.len()).filter(|&i| depth[i] % 2 == 0) {
            let holes: Vec<_> = (0..loops.len()).filter(|&j| depth[j] == depth[i] + 1 && loops[i].contains(loops[j].sample())).map(|j| &rings[j]).collect();
            let (points, faces, holes) = steps.pierced(&rings[i], &holes);
            let id = self.id_for(&node.origin.call);
            self.push_polyhedron(&id, &points, &faces, &holes);
            solids.push(id);
        }
        let id = format!("{} · union", node.origin.call);
        Ok(self.union_of(solids, &id))
    }

    /// A full-turn rotate_extrude of one circle off the axis is a torus.
    fn torus(&mut self, id: &str, shape: &Shape2, angle: &Term) -> Option<String> {
        let Shape2::Loop(Loop2 { curve: Curve2::Circle { center, radius }, symbolic }) = shape else { return None };
        if angle.value.abs() != 360.0 || center[1] != 0.0 || center[0] <= *radius {
            return None;
        }
        let (major, tube) = match symbolic {
            Some(Symbolic::Circle { r, x: Some(x) }) => (x.clone(), r.clone()),
            Some(Symbolic::Circle { r, x: None }) if center[0] == 0.0 => (Term::number(center[0]), r.clone()),
            _ => (Term::number(center[0]), Term::number(*radius)),
        };
        let mut params = self.with_colour(json!({ "majorRadius": major.json(), "tubeRadius": tube.json(), "arc": 360 }));
        params["transform"] = leaf_transform(true, &[Term::number(0.0), Term::number(0.0), Term::number(0.0)]);
        params["boolean"] = json!({ "targets": [], "operation": "NONE" });
        self.push("P.T", id, params, json!({}));
        Some(id.to_string())
    }

    /// One sketch of `loops` and its extrusion; `level` > 0 extrudes it past
    /// the caps (a tool or intersecting operand of a pushed-down Boolean).
    fn extruded_sketch(
        &mut self,
        id: &str,
        loops: &[Loop2],
        extrusion: &Extrusion,
        level: usize,
    ) -> String {
        // A linear extrusion's sketch is OpenSCAD's z = 0 plane. A revolve's
        // profile x is radial and its y is the axis (+Z), so the sketch's
        // normal is -Y.
        let origin = extrusion.origin;
        let basis = match &extrusion.kind {
            ExtrusionKind::Linear { .. } => json!({ "origin": origin, "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1] }),
            ExtrusionKind::Rotate { .. } => json!({ "origin": origin, "x": [1, 0, 0], "y": [0, 0, 1], "z": [0, -1, 0] }),
        };
        let sketch_id = self.unique(format!("{id} · sketch"));
        let axis_line = self.sketch(&sketch_id, loops, basis, matches!(extrusion.kind, ExtrusionKind::Rotate { .. }));
        let mut params = match &extrusion.kind {
            ExtrusionKind::Linear { height, center } => {
                let (mut forward, mut back) = if *center {
                    (height.affine(0.5, 0.0), height.affine(0.5, 0.0))
                } else {
                    (height.clone(), Term::number(0.0))
                };
                if level > 0 {
                    // Past both caps: the margin grows with each nested tool.
                    let margin = 0.5 * height.value * level as f64;
                    forward = Term::number(forward.value + margin);
                    back = Term::number(back.value + margin);
                    self.mark_text_unexpressible(height, "an extrusion pushed through a 2D Boolean");
                }
                json!({ "profile": sketch_id, "distance": forward.json(), "distanceBack": back.json() })
            }
            ExtrusionKind::Rotate { angle, left } => {
                // A positive revolve angle sweeps toward the sketch's +z,
                // which is local -Y here. OpenSCAD's turns anticlockwise about
                // +Z: toward +Y from x > 0, toward -Y from x < 0.
                let sense = if *left { 1.0 } else { -1.0 };
                let full = angle.value.abs() == 360.0;
                let sweep = if full || level > 0 { Term::number(360.0) } else { angle.affine(sense, 0.0) };
                json!({ "profile": sketch_id, "axis": format!("{sketch_id}:G{}", axis_line.unwrap_or(0)), "angle": sweep.json() })
            }
        };
        params = self.with_colour(params);
        params["boolean"] = json!({ "targets": [], "operation": "NONE" });
        let feature_type = match extrusion.kind {
            ExtrusionKind::Linear { .. } => "E",
            ExtrusionKind::Rotate { .. } => "R",
        };
        self.push(feature_type, id, params, json!({}));
        id.to_string()
    }

    /// Builds a 2D subtree whose loops cross as 3D Booleans of extruded leaves.
    fn push_down(
        &mut self,
        id: &str,
        shape: &Shape2,
        extrusion: &Extrusion,
        level: usize,
        node: &CsgNode,
    ) -> Result<Option<String>, OpenScadImportRefusal> {
        match shape {
            Shape2::Loop(l) => Ok(Some(self.extruded_sketch(id, std::slice::from_ref(l), extrusion, level))),
            Shape2::EvenOdd(loops) => {
                if Shape2::EvenOdd(loops.clone()).single_sketch().is_none() {
                    let refused = |m: &Self, why: String| m.refuse("openscad_polygon_paths_cross", node, format!("polygon paths that cross: {why}"));
                    return match self.even_odd(node, loops).map_err(|why| refused(self, why))? {
                        Some(filled) => self.push_down(id, &filled, extrusion, level, node),
                        None => Ok(None),
                    };
                }
                Ok(Some(self.extruded_sketch(id, loops, extrusion, level)))
            }
            Shape2::Union(parts) | Shape2::Difference(parts) | Shape2::Intersection(parts) => {
                let (operation, tool_level) = match shape {
                    Shape2::Union(_) => ("UNION", level),
                    Shape2::Difference(_) => ("SUBTRACT", level + 1),
                    _ => ("INTERSECT", level + 1),
                };
                let mut names = Vec::new();
                for (k, part) in parts.iter().enumerate() {
                    let part_level = if k == 0 { level } else { tool_level };
                    let part_id = self.unique(format!("{id} · {} {}", part.call(), k + 1));
                    names.push(self.push_down(&part_id, part, extrusion, part_level, node)?);
                }
                let mut names = names.into_iter();
                let target = names.next().flatten();
                let tools: Vec<String> = names.flatten().collect();
                let Some(target) = target else { return Ok(None) };
                if !tools.is_empty() {
                    let bid = self.unique(format!("{id} · {}", shape.call()));
                    self.boolean(&bid, &target, operation, &tools);
                }
                Ok(Some(target))
            }
        }
    }

    // -- 2D ------------------------------------------------------------------

    /// The 2D subtree under an extrusion, with its 2D transforms applied.
    fn shape2(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        self.go_on(node)?;
        let before = self.flattened;
        let shape = self.shape2_of(node, at)?;
        if shape.is_none() {
            self.nothing_made(node);
        }
        // As in 3D (`boolean_node`): a flattened shape is missed where nothing
        // is left of a difference or an intersection, and in a hull, a sum, an
        // offset or a resize.
        let missed = match node.kind {
            CsgKind::Difference | CsgKind::Intersection => shape.is_none(),
            CsgKind::Unbuilt { .. } | CsgKind::Offset { .. } | CsgKind::Resize { .. } => true,
            _ => false,
        };
        if missed {
            self.refuse_flattened(node, before)?;
        }
        Ok(shape)
    }

    fn shape2_of(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        let identity = *at == AFFINE2_IDENTITY;
        let leaf = |curve: Curve2, symbolic: Option<Symbolic>| Shape2::Loop(Loop2 { curve, symbolic });
        // OpenSCAD does not mix 2D and 3D: a 3D object among 2D shapes is left
        // out, whole where a group is one by its first object.
        if first_dimension(node) == Some(3) {
            self.warnings.push(format!(
                "line {}: {} is 3D among 2D shapes; left out (2D and 3D do not mix)",
                node.origin.line, node.origin.call
            ));
            return Ok(None);
        }
        Ok(match &node.kind {
            CsgKind::Square { size, center } => {
                let (w, h) = (size[0].value, size[1].value);
                if !w.is_finite() || !h.is_finite() {
                    self.dropped(node, "a size is not a finite number");
                    return Ok(None);
                }
                if w <= 0.0 || h <= 0.0 {
                    return Ok(None);
                }
                let (x0, y0) = if *center { (-w / 2.0, -h / 2.0) } else { (0.0, 0.0) };
                let corners = [[x0, y0], [x0 + w, y0], [x0 + w, y0 + h], [x0, y0 + h]];
                let points: Vec<[f64; 2]> = corners.iter().map(|p| apply2(at, *p)).collect();
                let symbolic = identity.then(|| Symbolic::Square { w: self.term(&size[0]), h: self.term(&size[1]), center: *center });
                if !identity {
                    self.computed(&size[0], "a 2D shape moved inside its sketch");
                    self.computed(&size[1], "a 2D shape moved inside its sketch");
                }
                Some(leaf(Curve2::Polygon(points), symbolic))
            }
            CsgKind::Circle { r, resolution } => {
                if !r.value.is_finite() {
                    self.dropped(node, "the radius is not a finite number");
                    return Ok(None);
                }
                if r.value <= 0.0 {
                    return Ok(None);
                }
                if let Some(sides) = resolution.drawn_polygon(r.value) {
                    self.computed(r, DRAWN_POLYGON);
                    let ring = drawn_polygon(r.value, sides).into_iter().map(|p| apply2(at, p)).collect();
                    return Ok(Some(leaf(Curve2::Polygon(ring), None)));
                }
                let center = apply2(at, [0.0, 0.0]);
                let u = linear2(at, [r.value, 0.0]);
                let v = linear2(at, [0.0, r.value]);
                let similar = same_number(dot2(u, u), dot2(v, v)) && dot2(u, v).abs() <= 1e-12 * dot2(u, u);
                let translation_only = at[0][0] == 1.0 && at[0][1] == 0.0 && at[1][0] == 0.0 && at[1][1] == 1.0;
                if !translation_only {
                    self.computed(r, "a circle scaled or turned inside its sketch");
                }
                let symbolic = translation_only.then(|| Symbolic::Circle { r: self.term(r), x: None });
                let curve = if similar {
                    Curve2::Circle { center, radius: dot2(u, u).sqrt() }
                } else {
                    Curve2::Ellipse { center, u, v }
                };
                Some(leaf(curve, symbolic))
            }
            CsgKind::Polygon { points, paths } => {
                let all: Vec<usize> = (0..points.len()).collect();
                let paths: Vec<&[usize]> = match paths {
                    Some(paths) => paths.iter().map(Vec::as_slice).collect(),
                    None => vec![all.as_slice()],
                };
                let mut loops = Vec::new();
                for path in paths {
                    let mut ring = Vec::new();
                    for &i in path {
                        let p = points.get(i).ok_or_else(|| self.refuse("openscad_polygon_index", node, format!("path index {i} is past the points")))?;
                        let q = apply2(at, *p);
                        if ring.last() != Some(&q) {
                            ring.push(q);
                        }
                    }
                    while ring.len() > 1 && ring.first() == ring.last() {
                        ring.pop();
                    }
                    if ring.len() < 3 {
                        continue;
                    }
                    // A path that crosses itself fills even-odd, as OpenSCAD
                    // fills it: its parts that do not, filled even-odd together
                    // (a bow tie's halves turn opposite ways, its area none).
                    let parts = if self_intersects(&ring) {
                        uncrossed(&ring).ok_or_else(|| self.refuse("openscad_polygon_self_intersecting", node, "a polygon path runs along itself"))?
                    } else if area2(&ring) == 0.0 {
                        continue;
                    } else {
                        vec![ring]
                    };
                    loops.extend(parts.into_iter().map(|ring| Loop2 { curve: Curve2::Polygon(ring), symbolic: None }));
                }
                match loops.len() {
                    0 => None,
                    1 => loops.pop().map(Shape2::Loop),
                    _ => Some(Shape2::EvenOdd(loops)),
                }
            }
            CsgKind::Transform { matrix, params, .. } => {
                if matrix.iter().flatten().any(|v| !v.is_finite()) {
                    self.dropped(node, "the transform is not finite");
                    return Ok(None);
                }
                // A 2D shape stays in its plane: only what the map does to x
                // and y counts (turned out of it, a shape is its shadow).
                if matrix[2] != [0.0, 0.0, 1.0, 0.0] {
                    self.warnings.push(format!("line {}: {} of a 2D shape keeps it in its plane; what it does along z is left out", node.origin.line, node.origin.call));
                }
                let local = [[matrix[0][0], matrix[0][1], matrix[0][3]], [matrix[1][0], matrix[1][1], matrix[1][3]]];
                if local[0][0] * local[1][1] == local[0][1] * local[1][0] {
                    self.flattened += 1;
                    self.dropped(node, "it flattens its child, which then has no area");
                    return Ok(None);
                }
                let composed = compose2(at, &local);
                // A circle's centre may follow a plain translate([x, 0]).
                if let (Some(&TransformOp::Translate), [cx, cy, _]) = (transform_op(node), params.as_slice()) {
                    if identity && node.children.len() == 1 && cy.value == 0.0 {
                        if let CsgKind::Circle { r, resolution } = &node.children[0].kind {
                            if r.value > 0.0 && cx.value != 0.0 && resolution.drawn_polygon(r.value).is_none() {
                                let x = self.term(cx);
                                let r = self.term(r);
                                let center = [cx.value, 0.0];
                                return Ok(Some(leaf(
                                    Curve2::Circle { center, radius: r.value },
                                    Some(Symbolic::Circle { r, x: Some(x) }),
                                )));
                            }
                        }
                    }
                }
                for n in params {
                    self.computed(n, "a 2D transform inside a sketch");
                }
                self.shapes2_union(node, &composed)?
            }
            CsgKind::Group | CsgKind::Render | CsgKind::Union => self.shapes2_union(node, at)?,
            CsgKind::Color { .. } => {
                self.warnings.push(format!("line {}: a colour inside a 2D shape is not kept", node.origin.line));
                self.shapes2_union(node, at)?
            }
            CsgKind::Difference => {
                let mut parts = Vec::new();
                for (k, child) in node.children.iter().enumerate() {
                    match self.shape2(child, at)? {
                        Some(s) => parts.push(s),
                        None if k == 0 => return Ok(None),
                        None => {}
                    }
                }
                match holes_left(&parts) {
                    Some(holes) => Some(holes),
                    None if parts.len() == 1 => parts.pop(),
                    None => Some(Shape2::Difference(parts)),
                }
            }
            CsgKind::Intersection => {
                let mut parts = Vec::new();
                for child in &node.children {
                    match self.shape2(child, at)? {
                        Some(s) => parts.push(s),
                        None => return Ok(None),
                    }
                }
                if parts.len() == 1 { parts.pop() } else { Some(Shape2::Intersection(parts)) }
            }
            CsgKind::Unbuilt { name, .. } if (name == "minkowski" || name == "hull") && node.children.is_empty() => {
                return Ok(None);
            }
            CsgKind::Unbuilt { name, .. } if name == "hull" => return self.hull2(node, at),
            CsgKind::Unbuilt { name, .. } if name == "minkowski" => return self.minkowski2(node, at),
            CsgKind::Unbuilt { name, .. } => {
                return Err(self.refuse("openscad_unbuilt", node, format!("{name}() is not built yet")))
            }
            CsgKind::Resize { size, auto } => return self.resize2(node, at, *size, *auto),
            CsgKind::Offset { distance, corners } => return self.offset2(node, at, *distance, *corners),
            CsgKind::Projection { cut } => return self.projection(node, at, *cut),
            CsgKind::Fill => return self.fill2(node, at),
            CsgKind::Drawing { file, regions, center } => {
                let refused = |m: &mut Self, why: String| m.refuse("openscad_import_drawing", node, format!("'{file}': {why}"));
                let regions = match regions {
                    Ok(regions) => regions,
                    Err(why) => return Err(refused(self, why.clone())),
                };
                // `center` moves the drawing's own bounding box onto the
                // origin, before the transforms above it.
                let mut at = *at;
                if *center {
                    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                    for l in regions.iter().flatten() {
                        let curve = drawing_curve(l, &AFFINE2_IDENTITY).map_err(|why| refused(self, why))?;
                        let (a, b) = Loop2 { curve, symbolic: None }.bbox();
                        for k in 0..2 {
                            lo[k] = lo[k].min(a[k]);
                            hi[k] = hi[k].max(b[k]);
                        }
                    }
                    if lo[0].is_finite() {
                        let shift = [[1.0, 0.0, -(lo[0] + hi[0]) / 2.0], [0.0, 1.0, -(lo[1] + hi[1]) / 2.0]];
                        at = compose2(&at, &shift);
                    }
                }
                regions_shape(regions, &at).map_err(|why| refused(self, why))?
            }
            CsgKind::Text { regions, measures } => match regions {
                Ok(regions) => {
                    // Laid out here: its size and spacing are written as numbers.
                    for n in measures {
                        self.computed(n, "a text() is laid out at import");
                    }
                    regions_shape(regions, at).map_err(|why| self.refuse("openscad_text", node, format!("text(): {why}")))?
                }
                Err(why) => return Err(self.refuse("openscad_text", node, format!("text(): {why}"))),
            },
            // Every other kind is 3D, left out above.
            _ => return Ok(None),
        })
    }

    /// `projection()`: the 3D children, united, seen from above. With `cut`,
    /// their section by z = 0 as OpenSCAD takes it: where the material lies
    /// just above the plane (a face lying in it counts with material above
    /// it, not below). Without, their shadow on that plane. The children are
    /// built here, apart from the history, and their outlines read exactly:
    /// lines, circles and ellipses. A 2D child is left out, as OpenSCAD
    /// leaves it. Every variable the children use is written as a number, as
    /// the outline is computed here.
    fn projection(&mut self, node: &CsgNode, at: &Affine2, cut: bool) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        let call = if cut { "projection(cut = true)" } else { "projection()" };
        let solid_children: Vec<&CsgNode> = node
            .children
            .iter()
            .filter(|child| {
                let flat = first_dimension(child) == Some(2);
                if flat {
                    self.warnings.push(format!("line {}: {} is 2D inside projection(); left out (projection() takes 3D objects)", child.origin.line, child.origin.call));
                }
                !flat
            })
            .collect();
        let Some(apart) = self.apart(&solid_children, "a projection is computed at import")? else { return Ok(None) };
        let refused = |m: &mut Self, why: String| m.refuse("openscad_projection", node, format!("{call}: {why}"));
        let regions = if cut {
            super::openscad_section::section_regions(&apart.features, &apart.solid, &[], self.watch).and_then(touching_apart).map_err(|why| refused(self, why))?
        } else {
            self.shadow(node, &apart).map_err(|why| refused(self, why))?
        };
        regions_shape(&regions, at).map_err(|why| refused(self, why))
    }

    /// The 3D `children` mapped apart from the history, to be built and
    /// measured at import: their features (the solids united) and the
    /// solid's name, with every variable they use written as a number (and
    /// baked in the history too, for `reason`). `None` when they make nothing.
    fn apart(&mut self, children: &[&CsgNode], reason: &'static str) -> Result<Option<Apart>, OpenScadImportRefusal> {
        // Which variables the children use, then the children with all of
        // them written as numbers.
        let mut baked = self.baked.clone();
        let referenced = {
            let mut probe = Mapper::new(self.files, self.variables, self.baked, self.watch);
            probe.three_d = true;
            for child in children {
                probe.node(child)?;
            }
            probe.referenced.into_iter().chain(probe.unexpressible.into_keys()).collect::<Vec<_>>()
        };
        for name in referenced {
            self.unexpressible.entry(name.clone()).or_insert(reason);
            baked.entry(name).or_insert(reason);
        }
        let mut sub = Mapper::new(self.files, self.variables, &baked, self.watch);
        sub.three_d = true;
        let mut solids = Vec::new();
        for child in children {
            solids.extend(sub.node(child)?);
            sub.refuse_flattened(child, 0)?;
        }
        self.warnings.extend(sub.warnings.drain(..));
        let Some(first) = solids.first().cloned() else { return Ok(None) };
        if solids.len() > 1 {
            let id = sub.unique("apart · union".to_string());
            sub.boolean(&id, &first, "UNION", &solids[1..]);
        }
        Ok(Some(Apart { features: sub.features, solid: first, baked }))
    }

    /// A 2D `resize(newsize, auto)`, as the 3D one along x and y: the box of
    /// the children's outlines, exactly (worked out here when they overlap),
    /// then the children mapped again scaled about the origin. The scale is
    /// computed, so the variables the children use are written as numbers.
    fn resize2(&mut self, node: &CsgNode, at: &Affine2, size: [f64; 3], auto: [bool; 3]) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        const COMPUTED: &str = "a resize() is computed at import";
        if !(size[0] > 0.0 || size[1] > 0.0) {
            return self.shapes2_union(node, at);
        }
        let (child, referenced) = {
            let mut probe = Mapper::new(self.files, self.variables, self.baked, self.watch);
            let child = probe.shapes2_union(node, &AFFINE2_IDENTITY)?;
            (child, probe.referenced.into_iter().chain(probe.unexpressible.into_keys()).collect::<Vec<_>>())
        };
        let Some(child) = child else { return Ok(None) };
        let mut baked = self.baked.clone();
        for name in referenced {
            self.unexpressible.entry(name.clone()).or_insert(COMPUTED);
            baked.entry(name).or_insert(COMPUTED);
        }
        let outlines: Vec<Loop2> = match child.single_sketch() {
            Some(loops) => loops,
            None => self
                .flat_regions(node, &baked, &child)
                .and_then(|regions| {
                    regions
                        .iter()
                        .filter_map(|region| region.first())
                        .map(|outline| drawing_curve(outline, &AFFINE2_IDENTITY).map(|curve| Loop2 { curve, symbolic: None }))
                        .collect()
                })
                .map_err(|why| self.refuse("openscad_resize", node, format!("resize(): {why}")))?,
        };
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for l in &outlines {
            let (a, b) = l.bbox();
            for k in 0..2 {
                lo[k] = lo[k].min(a[k]);
                hi[k] = hi[k].max(b[k]);
            }
        }
        if !lo[0].is_finite() {
            return Ok(None);
        }
        (lo[2], hi[2]) = (0.0, 0.0);
        let scale = resize_scale([size[0], size[1], 0.0], [auto[0], auto[1], false], lo, hi).unwrap_or_else(|| {
            self.warnings.push(format!("line {}: resize() of an object flat along a sized axis leaves it unchanged", node.origin.line));
            [1.0; 3]
        });
        let scaled = compose2(at, &[[scale[0], 0.0, 0.0], [0.0, scale[1], 0.0]]);
        self.shapes2_union(node, &scaled)
    }

    /// The shadow on z = 0 of a solid mapped apart, as plain regions.
    fn shadow(&self, node: &CsgNode, apart: &Apart) -> Result<Vec<Vec<DrawingLoop>>, String> {
        let sheets = super::openscad_section::shadow_sheets(&apart.features, &apart.solid, self.watch)?;
        self.united(node, &apart.baked, sheets)
    }

    /// The exact box of a solid mapped apart: x and y from its shadow's
    /// outlines, z from its shadow turned a quarter about y (z onto x).
    /// `None` when it is empty.
    fn apart_box(&self, node: &CsgNode, apart: &Apart) -> Result<Option<([f64; 3], [f64; 3])>, String> {
        let outline_box = |regions: &[Vec<DrawingLoop>]| -> Result<Option<([f64; 2], [f64; 2])>, String> {
            let mut b: Option<([f64; 2], [f64; 2])> = None;
            for outline in regions.iter().filter_map(|region| region.first()) {
                let (lo, hi) = Loop2 { curve: drawing_curve(outline, &AFFINE2_IDENTITY)?, symbolic: None }.bbox();
                b = Some(match b {
                    None => (lo, hi),
                    Some((l, h)) => ([l[0].min(lo[0]), l[1].min(lo[1])], [h[0].max(hi[0]), h[1].max(hi[1])]),
                });
            }
            Ok(b)
        };
        let Some((lo, hi)) = outline_box(&self.shadow(node, apart)?)? else { return Ok(None) };
        let mut turned = apart.features.clone();
        let transform = json!({ "position": [0, 0, 0], "rotationEuler": [0, 90, 0], "scale": [1, 1, 1] });
        turned.push(json!({ "type": "XFORM", "persistentData": {},
            "inputParams": { "id": "apart · turned", "solids": [apart.solid], "pivot": "ORIGIN", "copy": false, "emptyOperands": "empty-set", "transform": transform } }));
        let turned = Apart { features: turned, solid: apart.solid.clone(), baked: apart.baked.clone() };
        let Some((zlo, zhi)) = outline_box(&self.shadow(node, &turned)?)? else { return Ok(None) };
        Ok(Some(([lo[0], lo[1], zlo[0]], [hi[0], hi[1], zhi[0]])))
    }

    /// Sheets that may overlap or touch, united: each extruded across z = 0,
    /// the prisms joined, and the join's section read back. Each must be a
    /// plain region (its outlines apart) or one plane face's (whose outlines
    /// may touch at a point), or it may cover itself twice and is refused.
    fn united(&self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, sheets: Vec<(Vec<DrawingLoop>, bool)>) -> Result<Vec<Vec<DrawingLoop>>, String> {
        let (mut regions, mut shapes) = (Vec::new(), Vec::new());
        // The widest outline bounds the sheet, the others its holes.
        let width = |l: &DrawingLoop| match l {
            DrawingLoop::Path(segments) => {
                let ends = segments.iter().map(piece_box).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), (a, b)| (lo.min(a[0]), hi.max(b[0])));
                ends.1 - ends.0
            }
            DrawingLoop::Circle { radius, .. } => 2.0 * radius,
            DrawingLoop::Ellipse { u, v, .. } => 2.0 * u[0].hypot(v[0]),
        };
        for (mut sheet, plane) in sheets {
            sheet.sort_by(|a, b| width(b).total_cmp(&width(a)));
            for region in touching_apart(vec![sheet])? {
                let Some(shape) = regions_shape(std::slice::from_ref(&region), &AFFINE2_IDENTITY)? else { continue };
                if !plane && shape.single_sketch().is_none() {
                    return Err("a sheet of faces looking up overlaps itself seen from above, which is not built yet".into());
                }
                shapes.push(shape);
                regions.push(region);
            }
        }
        match shapes.len() {
            0 => Ok(Vec::new()),
            1 => Ok(regions),
            _ => self.flat_regions(node, baked, &Shape2::Union(shapes)),
        }
    }

    /// The regions a 2D shape fills, each its outline first, then its holes,
    /// worked out in a scene of its own: the shape extruded across z = 0 and
    /// the solid's section read back. So shapes that overlap or touch come
    /// out apart. Computed: the shape's expressions are left out.
    fn flat_regions(&self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, shape: &Shape2) -> Result<Vec<Vec<DrawingLoop>>, String> {
        let mut sub = Mapper::new(self.files, self.variables, baked, self.watch);
        sub.scratch = true;
        let across = Extrusion { kind: ExtrusionKind::Linear { height: Term::number(2.0), center: true }, origin: [0.0; 3] };
        let id = sub.unique("flat".to_string());
        let Some(solid) = sub.push_down(&id, &shape.numeric(), &across, 0, node).map_err(|refusal| refusal.message)? else { return Ok(Vec::new()) };
        let mut cubics = Vec::new();
        shape.each_loop(&mut |l| {
            if let Curve2::Path(segments) = &l.curve {
                cubics.extend(segments.iter().filter_map(|g| if let DrawingSegment::Cubic { p } = g { Some(*p) } else { None }));
            }
        });
        super::openscad_section::section_regions(&sub.features, &solid, &cubics, self.watch).and_then(touching_apart)
    }

    /// Outlines that meet, filled even-odd as OpenSCAD fills a polygon's
    /// paths: each one added in turn in a scene of its own (the fill so far
    /// less it, joined with it less the fill so far), the fill kept as its regions
    /// joined, each its outline less its holes. `None` when nothing is left.
    fn even_odd(&self, node: &CsgNode, loops: &[Loop2]) -> Result<Option<Shape2>, String> {
        let mut fill: Option<Shape2> = None;
        for l in loops {
            let l = Shape2::Loop(Loop2 { curve: l.curve.clone(), symbolic: None });
            let Some(so_far) = fill.take() else {
                fill = Some(l);
                continue;
            };
            // Each less the other, joined: no empty piece where they only touch.
            let either = Shape2::Union(vec![Shape2::Difference(vec![so_far.clone(), l.clone()]), Shape2::Difference(vec![l, so_far])]);
            let mut regions = Vec::new();
            for region in self.flat_regions(node, self.baked, &either)? {
                let mut parts = region
                    .iter()
                    .map(|d| drawing_curve(d, &AFFINE2_IDENTITY).map(|curve| Shape2::Loop(Loop2 { curve, symbolic: None })))
                    .collect::<Result<Vec<_>, _>>()?;
                regions.push(if parts.len() == 1 { parts.pop().expect("an outline") } else { Shape2::Difference(parts) });
            }
            fill = match regions.len() {
                0 => None,
                1 => regions.pop(),
                _ => Some(Shape2::Union(regions)),
            };
        }
        Ok(fill)
    }

    /// `fill()`: the 2D children united, each hole filled, and with it what
    /// lay inside the hole: each outline that no other one holds. When the
    /// children's outlines lie apart they are kept as they are (and keep
    /// their expressions); otherwise the union is worked out here, and every
    /// variable the children use is written as a number.
    fn fill2(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        const COMPUTED: &str = "a fill() of shapes that overlap or touch is computed at import";
        let Some(child) = self.shapes2_union(node, at)? else { return Ok(None) };
        let loops = match child.single_sketch() {
            Some(loops) => loops,
            None => {
                let baked = self.bake_children2(node, at, COMPUTED)?;
                let refused = |m: &Self, why: String| m.refuse("openscad_fill", node, format!("fill(): {why}"));
                let regions = self.flat_regions(node, &baked, &child).map_err(|why| refused(self, why))?;
                regions
                    .iter()
                    .filter_map(|region| region.first())
                    .map(|outline| drawing_curve(outline, &AFFINE2_IDENTITY).map(|curve| Loop2 { curve, symbolic: None }))
                    .collect::<Result<Vec<_>, _>>()
                    .map_err(|why| refused(self, why))?
            }
        };
        let outer: Vec<Loop2> =
            (0..loops.len()).filter(|&i| (0..loops.len()).all(|j| j == i || !loops[j].contains(loops[i].sample()))).map(|i| loops[i].clone()).collect();
        let mut outer = outer;
        Ok(match outer.len() {
            0 => None,
            1 => outer.pop().map(Shape2::Loop),
            _ => Some(Shape2::EvenOdd(outer)),
        })
    }

    /// `hull()` in 2D: the convex hull of the children's outlines, exactly
    /// (pieces of their curves and straight segments tangent to two of
    /// them). It is computed, so the variables the children use are written
    /// as numbers. The hull of shapes joined is the hull of their outlines,
    /// so only a difference or an intersection among them is computed first.
    fn hull2(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        const COMPUTED: &str = "a hull() is computed at import";
        let baked = self.bake_children2(node, at, COMPUTED)?;
        let Some(child) = self.shapes2_union(node, at)? else { return Ok(None) };
        let mut segments = Vec::new();
        self.hull_segments(node, &baked, &child, &mut segments).map_err(|why| self.refuse("openscad_hull", node, format!("hull(): {why}")))?;
        let outline = super::openscad_hull2::hull_outline(&segments).map_err(|why| self.refuse("openscad_hull", node, format!("hull(): {why}")))?;
        let Some(outline) = outline else { return Ok(None) };
        Ok(Some(Shape2::Loop(Loop2 { curve: outline_curve(outline), symbolic: None })))
    }

    /// `hull()` of solids that include curved ones, where it is exactly an
    /// extrusion or a revolve of a 2D hull: every operand a prism along z
    /// over the same heights (cylinders, cubes, plain linear extrusions:
    /// the hull of their sections, extruded), or every operand turned about
    /// one line along z (cylinders, cones, spheres, full rotate_extrudes: the
    /// hull of their half sections and their reach along the axis,
    /// revolved). `None` for any other hull, which the HULL feature builds.
    fn curved_hull3(&mut self, node: &CsgNode) -> Result<Option<String>, OpenScadImportRefusal> {
        const COMPUTED: &str = "a hull() is computed at import";
        // Read first without marking anything, so a hull this does not
        // build leaves no variables written as numbers.
        let leaves = {
            let mut probe = Mapper::new(self.files, self.variables, self.baked, self.watch);
            let mut leaves = Vec::new();
            match node.children.iter().try_fold(true, |ok, c| Ok::<_, OpenScadImportRefusal>(ok && probe.hull_leaves(c, &IDENTITY, &mut leaves)?)) {
                Ok(true) => leaves,
                _ => return Ok(None),
            }
        };
        // A hull of flat solids is the HULL feature's, but for a cylinder
        // drawn as its polygon: its turned corners meet the hull's other
        // corners nearly in line, which the 2D hull takes exactly.
        if !leaves.iter().any(|l| l.curved || l.drawn) {
            return Ok(None);
        }
        let near = |a: f64, b: f64, size: f64| (a - b).abs() <= 1e-12 * size.max(1.0);
        let size = leaves.iter().flat_map(|l| l.prism.iter().flat_map(|p| p.0).chain(l.turned.iter().flat_map(|t| t.0))).fold(0.0f64, |m, v| m.max(v.abs()));
        let prism = leaves.iter().all(|l| l.prism.as_ref().is_some_and(|p| near(p.0[0], leaves[0].prism.as_ref().unwrap().0[0], size) && near(p.0[1], leaves[0].prism.as_ref().unwrap().0[1], size)));
        let turned = !prism && leaves.iter().all(|l| l.turned.as_ref().is_some_and(|t| near(t.0[0], leaves[0].turned.as_ref().unwrap().0[0], size) && near(t.0[1], leaves[0].turned.as_ref().unwrap().0[1], size)));
        if !prism && !turned {
            return Ok(None);
        }
        let mut leaves = Vec::new();
        for c in &node.children {
            self.hull_leaves(c, &IDENTITY, &mut leaves)?;
        }
        for l in &leaves {
            for n in &l.sizes {
                self.computed(n, COMPUTED);
            }
        }
        let refuse = |m: &Self, why: String| m.refuse("openscad_hull", node, format!("hull(): {why}"));
        let id = self.id_for("hull");
        if prism {
            let [z0, z1] = leaves[0].prism.as_ref().unwrap().0;
            let segments: Vec<DrawingSegment> = leaves.into_iter().flat_map(|l| l.prism.unwrap().1).collect();
            let Some(outline) = super::openscad_hull2::hull_outline(&segments).map_err(|why| refuse(self, why))? else { return Ok(None) };
            let extrusion = Extrusion { kind: ExtrusionKind::Linear { height: Term::number(z1 - z0), center: false }, origin: [0.0, 0.0, z0] };
            let loops = [Loop2 { curve: outline_curve(outline), symbolic: None }];
            return Ok(Some(self.extruded_sketch(&id, &loops, &extrusion, 0)));
        }
        let [x, y] = leaves[0].turned.as_ref().unwrap().0;
        let mut segments: Vec<DrawingSegment> = leaves.into_iter().flat_map(|l| l.turned.unwrap().1).collect();
        // Its reach along the axis, on the axis.
        for d in [-1.0, 1.0] {
            let z = d * super::openscad_hull2::reach(&segments, [0.0, d]);
            segments.push(DrawingSegment::Line { a: [0.0, z], b: [0.0, z] });
        }
        let Some(outline) = super::openscad_hull2::hull_outline(&segments).map_err(|why| refuse(self, why))? else { return Ok(None) };
        let extrusion = Extrusion { kind: ExtrusionKind::Rotate { angle: Term::number(360.0), left: false }, origin: [x, y, 0.0] };
        let loops = [Loop2 { curve: outline_curve(outline), symbolic: None }];
        Ok(Some(self.extruded_sketch(&id, &loops, &extrusion, 0)))
    }

    /// The leaves under a 3D `hull()` operand, in the hull's frame `m`, as
    /// prisms along z and as solids turned about a line along z where they
    /// are; `false` where one is neither (or anything else the hull holds).
    fn hull_leaves(&mut self, node: &CsgNode, m: &Matrix, out: &mut Vec<HullLeaf>) -> Result<bool, OpenScadImportRefusal> {
        // Along z, z stays apart from x and y.
        let upright = m[0][2] == 0.0 && m[1][2] == 0.0 && m[2][0] == 0.0 && m[2][1] == 0.0 && m[2][2] > 0.0;
        let at: Affine2 = [[m[0][0], m[0][1], m[0][3]], [m[1][0], m[1][1], m[1][3]]];
        let z = |v: f64| m[2][2] * v + m[2][3];
        // The scale of x and y where they are only turned and scaled alike.
        let similar = (same_number(m[0][0], m[1][1]) && same_number(m[0][1], -m[1][0])).then(|| (m[0][0] * m[0][0] + m[0][1] * m[0][1]).sqrt());
        let circle = |center: [f64; 2], radius: f64| {
            let a = [center[0] + radius, center[1]];
            DrawingSegment::Arc { center, radius, a, b: a }.moved(|p| apply2(&at, p), |v| linear2(&at, v), similar)
        };
        let turned_axis = [m[0][3], m[1][3]];
        match &node.kind {
            CsgKind::Group | CsgKind::Union | CsgKind::Render => {
                for c in &node.children {
                    if !self.hull_leaves(c, m, out)? {
                        return Ok(false);
                    }
                }
                Ok(true)
            }
            CsgKind::Transform { matrix, .. } => {
                let inner: Matrix = std::array::from_fn(|i| std::array::from_fn(|j| (0..4).map(|k| m[i][k] * matrix[k][j]).sum()));
                for c in &node.children {
                    if !self.hull_leaves(c, &inner, out)? {
                        return Ok(false);
                    }
                }
                Ok(true)
            }
            CsgKind::Cylinder { h, r1, r2, center, resolution } if upright => {
                let (hv, a, b) = (h.value, r1.value, r2.value);
                if !(hv.is_finite() && a.is_finite() && b.is_finite()) || a < 0.0 || b < 0.0 {
                    return Ok(false);
                }
                if hv <= 0.0 || (a <= 0.0 && b <= 0.0) {
                    return Ok(true);
                }
                let z0 = if *center { -0.5 * hv } else { 0.0 };
                let heights = [z(z0), z(z0 + hv)];
                let sides = resolution.drawn_polygon(a.max(b));
                let section = match sides {
                    _ if a != b => None,
                    Some(n) => {
                        let ring: Vec<[f64; 2]> = drawn_polygon(a, n).into_iter().map(|p| apply2(&at, p)).collect();
                        Some((0..ring.len()).map(|i| DrawingSegment::Line { a: ring[i], b: ring[(i + 1) % ring.len()] }).collect())
                    }
                    None => Some(vec![circle([0.0, 0.0], a)]),
                };
                let turned = match (sides, similar) {
                    (None, Some(s)) => {
                        let ring = [[0.0, heights[0]], [s * a, heights[0]], [s * b, heights[1]], [0.0, heights[1]]];
                        Some((turned_axis, (0..4).map(|i| DrawingSegment::Line { a: ring[i], b: ring[(i + 1) % 4] }).collect()))
                    }
                    _ => None,
                };
                out.push(HullLeaf { prism: section.map(|s| (heights, s)), turned, curved: sides.is_none(), drawn: sides.is_some(), sizes: vec![h.clone(), r1.clone(), r2.clone()] });
                Ok(true)
            }
            CsgKind::Sphere { r, .. } if upright => {
                let (Some(s), true) = (similar, r.value.is_finite()) else { return Ok(false) };
                if r.value <= 0.0 {
                    return Ok(true);
                }
                let (across, along, c) = (s * r.value, m[2][2] * r.value, m[2][3]);
                let half = if same_number(across, along) {
                    DrawingSegment::Arc { center: [0.0, c], radius: across, a: [0.0, c - across], b: [0.0, c + across] }
                } else {
                    DrawingSegment::EllipseArc { center: [0.0, c], u: [across, 0.0], v: [0.0, along], a: [0.0, c - along], b: [0.0, c + along] }
                };
                out.push(HullLeaf { prism: None, turned: Some((turned_axis, vec![half])), curved: true, drawn: false, sizes: vec![r.clone()] });
                Ok(true)
            }
            CsgKind::Cube { size, center } if upright => {
                let v = [size[0].value, size[1].value, size[2].value];
                if !v.iter().all(|v| v.is_finite()) {
                    return Ok(false);
                }
                if v.iter().any(|v| *v <= 0.0) {
                    return Ok(true);
                }
                let o: [f64; 3] = std::array::from_fn(|i| if *center { -0.5 * v[i] } else { 0.0 });
                let ring: Vec<[f64; 2]> = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]].iter().map(|k| apply2(&at, [o[0] + k[0] * v[0], o[1] + k[1] * v[1]])).collect();
                let section = (0..4).map(|i| DrawingSegment::Line { a: ring[i], b: ring[(i + 1) % 4] }).collect();
                out.push(HullLeaf { prism: Some(([z(o[2]), z(o[2] + v[2])], section)), turned: None, curved: false, drawn: false, sizes: size.to_vec() });
                Ok(true)
            }
            CsgKind::LinearExtrude { height, center, twist, scale, .. } if upright => {
                if *twist != 0.0 || *scale != [1.0, 1.0] || !height.value.is_finite() {
                    return Ok(false);
                }
                if height.value <= 0.0 {
                    return Ok(true);
                }
                let z0 = if *center { -0.5 * height.value } else { 0.0 };
                let section = match self.hull_section(node, &at)? {
                    Some(Some(section)) => section,
                    Some(None) => return Ok(true),
                    None => return Ok(false),
                };
                let curved = section.iter().any(|s| !matches!(s, DrawingSegment::Line { .. }));
                out.push(HullLeaf { prism: Some(([z(z0), z(z0 + height.value)], section)), turned: None, curved, drawn: false, sizes: vec![height.clone()] });
                Ok(true)
            }
            CsgKind::RotateExtrude { angle, .. } if upright && angle.value.abs() == 360.0 => {
                let Some(s) = similar else { return Ok(false) };
                let profile = match self.hull_section(node, &AFFINE2_IDENTITY)? {
                    Some(Some(profile)) => profile,
                    Some(None) => return Ok(true),
                    None => return Ok(false),
                };
                if profile.iter().any(|g| g.start()[0] < 0.0 || g.end()[0] < 0.0) || super::openscad_hull2::reach(&profile, [-1.0, 0.0]) > 0.0 {
                    return Ok(false);
                }
                let (sz, c) = (m[2][2], m[2][3]);
                let scale = same_number(s, sz).then_some(s);
                let profile = profile.into_iter().map(|g| g.moved(|p| [s * p[0], sz * p[1] + c], |v| [s * v[0], sz * v[1]], scale)).collect();
                out.push(HullLeaf { prism: None, turned: Some((turned_axis, profile)), curved: true, drawn: false, sizes: Vec::new() });
                Ok(true)
            }
            _ => Ok(false),
        }
    }

    /// The outlines of an extrusion's 2D children mapped by `at`, as
    /// segments: `Some(None)` when they make nothing, `None` when they
    /// cannot be read. Their variables are written as numbers.
    fn hull_section(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Option<Vec<DrawingSegment>>>, OpenScadImportRefusal> {
        let baked = self.bake_children2(node, at, "a hull() is computed at import")?;
        let Some(shape) = self.shapes2_union(node, at)? else { return Ok(Some(None)) };
        let mut segments = Vec::new();
        Ok(self.hull_segments(node, &baked, &shape, &mut segments).ok().map(|_| Some(segments)))
    }

    /// The outlines of `shape` as segments, for its hull: a full circle or
    /// ellipse as one arc from a point back to it.
    fn hull_segments(&self, node: &CsgNode, baked: &BTreeMap<String, &'static str>, shape: &Shape2, out: &mut Vec<DrawingSegment>) -> Result<(), String> {
        let line_ring = |ring: &[[f64; 2]], out: &mut Vec<DrawingSegment>| out.extend((0..ring.len()).map(|i| DrawingSegment::Line { a: ring[i], b: ring[(i + 1) % ring.len()] }));
        match shape {
            Shape2::Loop(l) => match &l.curve {
                Curve2::Polygon(ring) => line_ring(ring, out),
                Curve2::Circle { center, radius } => {
                    let a = [center[0] + radius, center[1]];
                    out.push(DrawingSegment::Arc { center: *center, radius: *radius, a, b: a });
                }
                Curve2::Ellipse { center, u, v } => {
                    let a = [center[0] + u[0], center[1] + u[1]];
                    out.push(DrawingSegment::EllipseArc { center: *center, u: *u, v: *v, a, b: a });
                }
                Curve2::Path(segments) => out.extend(segments.iter().cloned()),
            },
            Shape2::EvenOdd(loops) => {
                for l in loops {
                    self.hull_segments(node, baked, &Shape2::Loop(l.clone()), out)?;
                }
            }
            Shape2::Union(parts) => {
                for part in parts {
                    self.hull_segments(node, baked, part, out)?;
                }
            }
            Shape2::Difference(_) | Shape2::Intersection(_) => {
                for region in self.flat_regions(node, baked, shape)? {
                    for outline in region.iter().take(1) {
                        let curve = drawing_curve(outline, &AFFINE2_IDENTITY)?;
                        self.hull_segments(node, baked, &Shape2::Loop(Loop2 { curve, symbolic: None }), out)?;
                    }
                }
            }
        }
        Ok(())
    }

    /// Every variable the 2D children use written as a number, for `reason`:
    /// in the history, and in the map returned for a scene of their own.
    fn bake_children2(&mut self, node: &CsgNode, at: &Affine2, reason: &'static str) -> Result<BTreeMap<String, &'static str>, OpenScadImportRefusal> {
        let referenced = {
            let mut probe = Mapper::new(self.files, self.variables, self.baked, self.watch);
            probe.shapes2_union(node, at)?;
            probe.referenced.into_iter().chain(probe.unexpressible.into_keys()).collect::<Vec<_>>()
        };
        let mut baked = self.baked.clone();
        for name in referenced {
            self.unexpressible.entry(name.clone()).or_insert(reason);
            baked.entry(name).or_insert(reason);
        }
        Ok(baked)
    }

    /// `offset()`: each outline of the children moved out by `distance` (a
    /// hole's in), its corners turned as `corners` says, exactly, in the
    /// offset's own frame and then mapped by `at`. Children that overlap or
    /// touch are united first, and outlines that run together once moved
    /// are united after, each in a scene of its own; the offset is computed,
    /// so the variables the children use are written as numbers.
    fn offset2(&mut self, node: &CsgNode, at: &Affine2, distance: f64, corners: OffsetCorners) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        let refuse = |m: &mut Self, why: String| m.refuse("openscad_offset", node, why);
        if !distance.is_finite() {
            return Err(refuse(self, "offset() by a distance that is not a finite number".into()));
        }
        if distance == 0.0 {
            return self.shapes2_union(node, at);
        }
        let Some(child) = self.shapes2_union(node, &AFFINE2_IDENTITY)? else { return Ok(None) };
        let baked = self.bake_children2(node, &AFFINE2_IDENTITY, "an offset() is computed at import")?;
        self.offset_shape(node, at, &baked, child, distance, corners)
    }

    /// `child` offset by `distance`, not zero, for `node`; `baked`: its
    /// variables written as numbers.
    fn offset_shape(&mut self, node: &CsgNode, at: &Affine2, baked: &BTreeMap<String, &'static str>, child: Shape2, distance: f64, corners: OffsetCorners) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        let refuse = |m: &mut Self, why: String| m.refuse("openscad_offset", node, why);
        let plain = |m: &mut Self, regions: &[Vec<DrawingLoop>], at: &Affine2| -> Result<Vec<Loop2>, OpenScadImportRefusal> {
            regions
                .iter()
                .flatten()
                .map(|d| drawing_curve(d, at).map(|curve| Loop2 { curve, symbolic: None }))
                .collect::<Result<_, _>>()
                .map_err(|why| refuse(m, format!("offset(): {why}")))
        };
        let loops = match child.single_sketch() {
            Some(loops) => loops,
            None => {
                let regions = self.flat_regions(node, baked, &child).map_err(|why| refuse(self, format!("offset(): {why}")))?;
                plain(self, &regions, &AFFINE2_IDENTITY)?
            }
        };
        let join = match corners {
            OffsetCorners::Round => OffsetJoin::Round,
            OffsetCorners::Miter => OffsetJoin::Sharp,
            OffsetCorners::Chamfer => OffsetJoin::Square,
        };
        // The shortest segment kept: one the sketch would still hold once mapped.
        let stretch = linear2(at, [1.0, 0.0]).iter().chain(linear2(at, [0.0, 1.0]).iter()).map(|v| v * v).sum::<f64>().sqrt();
        let tol = 1e-5 / stretch.max(f64::MIN_POSITIVE);
        // How deep each outline lies among the others: odd bounds a hole.
        let depths = |loops: &[Loop2]| -> Vec<usize> {
            (0..loops.len()).map(|i| (0..loops.len()).filter(|&j| j != i && loops[j].contains(loops[i].sample())).count()).collect()
        };
        let before = depths(&loops);
        let mut moved = Vec::new();
        for (l, &depth) in loops.iter().zip(&before) {
            let grow = if depth % 2 == 0 { distance } else { -distance };
            match offset_loop(l, grow, join, tol) {
                Ok(m) => moved.push(m),
                Err(_) if join == OffsetJoin::Round => return self.offset_swept(node, at, baked, &loops, &before, distance),
                Err(why) => return Err(refuse(self, why)),
            }
        }
        let out: Vec<DrawingLoop> = moved.iter().flatten().cloned().collect();
        let kept_depths: Vec<usize> = moved.iter().zip(&before).filter(|(m, _)| m.is_some()).map(|(_, &d)| d).collect();
        let local = plain(self, std::slice::from_ref(&out), &AFFINE2_IDENTITY)?;
        // While the outlines still lie apart and nest as they did, they are
        // the offset. Otherwise parts ran together, or a hole closed up or
        // swallowed its border: the offset of each region is its outline
        // moved, less its holes moved, and the regions' offsets united.
        let apart = (0..local.len()).all(|i| (i + 1..local.len()).all(|j| relation(&local[i], &local[j]) != Relation::Meets));
        let mut mapped = if apart && depths(&local) == kept_depths {
            plain(self, std::slice::from_ref(&out), at)?
        } else {
            let as_loop = |m: &mut Self, d: &DrawingLoop| -> Result<Shape2, OpenScadImportRefusal> {
                let curve = drawing_curve(d, &AFFINE2_IDENTITY).map_err(|why| refuse(m, format!("offset(): {why}")))?;
                Ok(Shape2::Loop(Loop2 { curve, symbolic: None }))
            };
            let mut regions = Vec::new();
            for (i, outline) in moved.iter().enumerate() {
                let Some(outline) = outline.as_ref().filter(|_| before[i] % 2 == 0) else { continue };
                let mut parts = vec![as_loop(self, outline)?];
                for (j, hole) in moved.iter().enumerate() {
                    if let Some(hole) = hole.as_ref().filter(|_| before[j] == before[i] + 1 && loops[i].contains(loops[j].sample())) {
                        parts.push(as_loop(self, hole)?);
                    }
                }
                regions.push(if parts.len() == 1 { parts.pop().expect("the outline") } else { Shape2::Difference(parts) });
            }
            let united = match regions.len() {
                0 => Ok(Vec::new()),
                1 => self.flat_regions(node, baked, &regions[0]),
                _ => self.flat_regions(node, baked, &Shape2::Union(regions)),
            }
            .map_err(|why| refuse(self, format!("offset(): {why}")))?;
            plain(self, &united, at)?
        };
        Ok(match mapped.len() {
            0 => None,
            1 => mapped.pop().map(Shape2::Loop),
            _ => Some(Shape2::EvenOdd(mapped)),
        })
    }

    /// A round offset whose outlines would split or run over themselves:
    /// everything within `distance` of the shape's outlines on the side it
    /// moves to (outside the shape growing, inside shrinking) joined to the
    /// shape, or taken from it; worked out in a scene of its own. `depths`:
    /// how many outlines hold each one (odd bounds a hole).
    #[allow(clippy::too_many_arguments)]
    fn offset_swept(&mut self, node: &CsgNode, at: &Affine2, baked: &BTreeMap<String, &'static str>, loops: &[Loop2], depths: &[usize], distance: f64) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        let refuse = |m: &Self, why: String| m.refuse("openscad_offset", node, format!("offset(): {why}"));
        let half = distance.abs();
        let circle = |center, radius| Shape2::Loop(Loop2 { curve: Curve2::Circle { center, radius }, symbolic: None });
        let mut swept = Vec::new();
        for (l, depth) in loops.iter().zip(depths) {
            match l.curve {
                Curve2::Circle { center, radius } if radius > half => swept.push(Shape2::Difference(vec![circle(center, radius + half), circle(center, radius - half)])),
                Curve2::Circle { center, radius } => swept.push(circle(center, radius + half)),
                _ => {
                    let travels = loop_travels(l).map_err(|why| refuse(self, why))?.ok_or_else(|| refuse(self, "an ellipse has no exact outline yet".into()))?;
                    let grow = if depth % 2 == 0 { distance } else { -distance };
                    for d in swept_side(&travels, grow).map_err(|why| refuse(self, why))? {
                        let curve = drawing_curve(&d, &AFFINE2_IDENTITY).map_err(|why| refuse(self, why))?;
                        swept.push(Shape2::Loop(Loop2 { curve, symbolic: None }));
                    }
                }
            }
        }
        let shape = Shape2::EvenOdd(loops.to_vec()).numeric();
        let shape = if distance > 0.0 {
            Shape2::Union(std::iter::once(shape).chain(swept).collect())
        } else {
            Shape2::Difference(vec![shape, Shape2::Union(swept)])
        };
        let regions = self.flat_regions(node, baked, &shape).map_err(|why| refuse(self, why))?;
        let mut mapped: Vec<Loop2> = regions
            .iter()
            .flatten()
            .map(|d| drawing_curve(d, at).map(|curve| Loop2 { curve, symbolic: None }))
            .collect::<Result<_, _>>()
            .map_err(|why| refuse(self, why))?;
        Ok(match mapped.len() {
            0 => None,
            1 => mapped.pop().map(Shape2::Loop),
            _ => Some(Shape2::EvenOdd(mapped)),
        })
    }

    fn shapes2_union(&mut self, node: &CsgNode, at: &Affine2) -> Result<Option<Shape2>, OpenScadImportRefusal> {
        let mut parts = Vec::new();
        for child in &node.children {
            if let Some(s) = self.shape2(child, at)? {
                parts.push(s);
            }
        }
        Ok(match parts.len() {
            0 => None,
            1 => parts.pop(),
            _ => Some(Shape2::Union(parts)),
        })
    }
}

/// A primitive's `transform` param: OpenSCAD's own placement of it. `turn_up`
/// turns the feature's +Y axis onto OpenSCAD's +Z (cylinders, cones, tori);
/// `offset` is the primitive's centring.
fn leaf_transform(turn_up: bool, offset: &[Term; 3]) -> Value {
    let rotation = if turn_up { json!([90, 0, 0]) } else { json!([0, 0, 0]) };
    json!({ "position": offset.iter().map(Term::json).collect::<Vec<_>>(), "rotationEuler": rotation, "scale": [1, 1, 1] })
}

fn transform_op(node: &CsgNode) -> Option<&TransformOp> {
    match &node.kind {
        CsgKind::Transform { op, .. } => Some(op),
        _ => None,
    }
}

/// The user module a group came from, or `None` for the language's own groups.
fn user_module(call: &str) -> Option<&str> {
    match call {
        "if" | "for" | "let" | "echo" | "assert" | "children" | "" => None,
        name => Some(name),
    }
}

fn refusal(files: &[String], class: &'static str, origin: &Provenance, message: impl Into<String>) -> OpenScadImportRefusal {
    OpenScadImportRefusal {
        class,
        message: message.into(),
        modules: origin.modules.iter().map(|m| m.name.clone()).collect(),
        file: files.get(origin.file as usize).cloned().unwrap_or_default(),
        line: origin.line,
    }
}

/// Whether `text` names `name` as a whole word.
fn mentions(text: &str, name: &str) -> bool {
    text.match_indices(name).any(|(i, _)| {
        let before = text[..i].chars().next_back();
        let after = text[i + name.len()..].chars().next();
        let word = |c: Option<char>| c.is_some_and(|c| c.is_ascii_alphanumeric() || c == '_');
        !word(before) && !word(after)
    })
}

fn hex_colour(rgba: &[f64; 4]) -> String {
    let byte = |v: f64| (v.clamp(0.0, 1.0) * 255.0).round() as u8;
    format!("#{:02x}{:02x}{:02x}", byte(rgba[0]), byte(rgba[1]), byte(rgba[2]))
}

/// A leaf under a 3D hull, in the hull's frame.
struct HullLeaf {
    /// Its heights and its section, where it is a prism along z.
    prism: Option<([f64; 2], Vec<DrawingSegment>)>,
    /// The line along z it is turned about (its x and y) and its half
    /// section there (radius, z), where it is turned.
    turned: Option<([f64; 2], Vec<DrawingSegment>)>,
    curved: bool,
    /// A cylinder built as the polygon the program asks for.
    drawn: bool,
    /// The sizes it is built from, written as numbers when the hull is built.
    sizes: Vec<Num>,
}

/// A hull's outline as one loop's curve: a lone circle or ellipse as itself,
/// straight sides as a polygon.
fn outline_curve(outline: Vec<DrawingSegment>) -> Curve2 {
    let full = |s: &DrawingSegment| s.start() == s.end();
    match outline.as_slice() {
        [DrawingSegment::Arc { center, radius, .. }] => Curve2::Circle { center: *center, radius: *radius },
        [DrawingSegment::EllipseArc { center, u, v, .. }] if full(&outline[0]) => Curve2::Ellipse { center: *center, u: *u, v: *v },
        _ if outline.iter().all(|s| matches!(s, DrawingSegment::Line { .. })) => Curve2::Polygon(outline.iter().map(DrawingSegment::start).collect()),
        _ => Curve2::Path(outline),
    }
}

/// Why a circle or cylinder drawn as a polygon has its sizes as numbers.
const DRAWN_POLYGON: &str = "a circle or cylinder with a few sides ($fn) is built as its polygon";

/// The corners of the regular polygon the reference program draws a circle
/// of radius `r` with: counter-clockwise, the first on +x. Corners mirrored
/// across an axis are mirrored exactly (each is found from its angle to the
/// nearer of +x and -x), so opposite sides are exactly parallel.
fn drawn_polygon(r: f64, sides: u32) -> Vec<[f64; 2]> {
    let n = f64::from(sides);
    (0..sides)
        .map(|k| {
            let m = k.min(sides - k);
            let y_sign = if k > sides - k { -1.0 } else { 1.0 };
            let (c, s) = if 4 * m == sides {
                (0.0, 1.0)
            } else if 4 * m > sides {
                let a = std::f64::consts::PI * (n - 2.0 * f64::from(m)) / n;
                (-a.cos(), a.sin())
            } else {
                let a = TAU * f64::from(m) / n;
                (a.cos(), a.sin())
            };
            [r * c, y_sign * r * s]
        })
        .collect()
}

/// A cylinder drawn with a few sides, as a polyhedron (faces clockwise seen
/// from outside, as a program writes them): a prism, a frustum, or a pyramid
/// where a radius is zero.
fn drawn_prism(h: f64, r1: f64, r2: f64, center: bool, sides: u32) -> (Vec<[f64; 3]>, Vec<Vec<usize>>) {
    let z0 = if center { -0.5 * h } else { 0.0 };
    let mut points = Vec::new();
    let mut ring = |r: f64, z: f64| -> Vec<usize> {
        let first = points.len();
        if r == 0.0 {
            points.push([0.0, 0.0, z]);
            return vec![first; sides as usize];
        }
        points.extend(drawn_polygon(r, sides).into_iter().map(|p| [p[0], p[1], z]));
        (first..points.len()).collect()
    };
    let (bottom, top) = (ring(r1, z0), ring(r2, z0 + h));
    let n = sides as usize;
    let mut faces = Vec::new();
    if r1 > 0.0 {
        faces.push(bottom.clone());
    }
    if r2 > 0.0 {
        faces.push(top.iter().rev().copied().collect());
    }
    for k in 0..n {
        let j = (k + 1) % n;
        let mut face = vec![bottom[k], top[k], top[j], bottom[j]];
        face.dedup();
        if face.len() == 4 && face[0] == face[3] {
            face.pop();
        }
        faces.push(face);
    }
    (points, faces)
}

/// The polyhedron's resolution by the kernel tolerance rule, over its own
/// corners: `max(1e-7 x diagonal, 64 eps x largest coordinate)`.
fn corner_resolution(points: &[[f64; 3]]) -> f64 {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut magnitude = 0.0_f64;
    for p in points {
        for k in 0..3 {
            low[k] = low[k].min(p[k]);
            high[k] = high[k].max(p[k]);
            magnitude = magnitude.max(p[k].abs());
        }
    }
    let diagonal = (0..3).map(|k| (high[k] - low[k]).powi(2)).sum::<f64>().sqrt();
    (1e-7 * diagonal).max(64.0 * f64::EPSILON * magnitude)
}

/// One weld of the import repair: corner `from` made corner `to`, `distance` apart.
struct Weld {
    from: usize,
    to: usize,
    distance: f64,
}

/// The corners with every corner within `r` of an earlier kept corner made
/// that corner, the faces on them, and the welds; `None` when nothing welds.
fn welded_corners(points: &[[f64; 3]], faces: &[Vec<usize>], r: f64) -> Option<(Vec<[f64; 3]>, Vec<Vec<usize>>, Vec<Weld>)> {
    if !(r.is_finite() && r > 0.0) {
        return None;
    }
    let cell = |p: &[f64; 3]| p.map(|c| (c / r).floor() as i64);
    let mut grid: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    let mut kept: Vec<[f64; 3]> = Vec::with_capacity(points.len());
    let mut kept_from: Vec<usize> = Vec::with_capacity(points.len());
    let mut welds = Vec::new();
    let mut index = Vec::with_capacity(points.len());
    for (i, p) in points.iter().enumerate() {
        let c = cell(p);
        let mut near: Option<(usize, f64)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &k in grid.get(&[c[0] + dx, c[1] + dy, c[2] + dz]).into_iter().flatten() {
                        let q = kept[k];
                        let d = ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt();
                        if d <= r && near.is_none_or(|(_, best)| d < best) {
                            near = Some((k, d));
                        }
                    }
                }
            }
        }
        match near {
            Some((k, distance)) => {
                welds.push(Weld { from: i, to: kept_from[k], distance });
                index.push(k);
            }
            None => {
                grid.entry(c).or_default().push(kept.len());
                index.push(kept.len());
                kept.push(*p);
                kept_from.push(i);
            }
        }
    }
    if welds.is_empty() {
        return None;
    }
    // An index past the corners stays past them: `kept` is never longer.
    let faces = faces.iter().map(|f| f.iter().map(|&i| index.get(i).copied().unwrap_or(i)).collect()).collect();
    Some((kept, faces, welds))
}

/// `resize`'s scale for a child whose box runs `lo` to `hi`: each axis given
/// (above zero) scaled to its size; an axis not given kept, or with `auto`
/// scaled by the largest scale given. None when the child is flat along an
/// axis given.
fn resize_scale(size: [f64; 3], auto: [bool; 3], lo: [f64; 3], hi: [f64; 3]) -> Option<[f64; 3]> {
    let given: Vec<usize> = (0..3).filter(|&i| size[i] > 0.0).collect();
    let mut scale = [1.0; 3];
    for &i in &given {
        let extent = hi[i] - lo[i];
        if !(extent > 0.0) {
            return None;
        }
        scale[i] = size[i] / extent;
    }
    if let Some(largest) = given.iter().map(|&i| scale[i]).reduce(f64::max) {
        for i in (0..3).filter(|&i| !given.contains(&i) && auto[i]) {
            scale[i] = largest;
        }
    }
    Some(scale)
}

/// The exact box of what `nodes` make under the affine map `m` (rows of a
/// 4 by 4 matrix): each solid's own extremes, joined. None where the tree
/// does not give it exactly (a difference, an intersection, an extrusion, a
/// part refused or empty) or nothing is made.
fn exact_box<'n>(nodes: impl Iterator<Item = &'n CsgNode>, m: &[[f64; 4]; 4]) -> Option<([f64; 3], [f64; 3])> {
    let mut found: Option<([f64; 3], [f64; 3])> = None;
    let mut join = |b: ([f64; 3], [f64; 3])| {
        found = Some(match found {
            None => b,
            Some((lo, hi)) => (
                [lo[0].min(b.0[0]), lo[1].min(b.0[1]), lo[2].min(b.0[2])],
                [hi[0].max(b.1[0]), hi[1].max(b.1[1]), hi[2].max(b.1[2])],
            ),
        })
    };
    let at = |p: [f64; 3]| -> [f64; 3] { std::array::from_fn(|i| m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3]) };
    let points_box = |points: &mut dyn Iterator<Item = [f64; 3]>| {
        let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in points {
            let q = at(p);
            for i in 0..3 {
                lo[i] = lo[i].min(q[i]);
                hi[i] = hi[i].max(q[i]);
            }
        }
        (lo, hi)
    };
    // A disc of radius r about `c` spanned by the unit axes x and y: on axis
    // i it reaches r |(M x, M y)_i| either side of M c.
    let disc = |c: [f64; 3], r: f64| -> ([f64; 3], [f64; 3]) {
        let q = at(c);
        let reach: [f64; 3] = std::array::from_fn(|i| r * m[i][0].hypot(m[i][1]));
        (std::array::from_fn(|i| q[i] - reach[i]), std::array::from_fn(|i| q[i] + reach[i]))
    };
    for node in nodes {
        match &node.kind {
            CsgKind::Cube { size, center } => {
                let s = [size[0].value, size[1].value, size[2].value];
                if !s.iter().all(|v| *v > 0.0) {
                    return None;
                }
                let o: [f64; 3] = std::array::from_fn(|i| if *center { -0.5 * s[i] } else { 0.0 });
                join(points_box(&mut (0..8).map(|k| std::array::from_fn(|i| o[i] + if k >> i & 1 == 1 { s[i] } else { 0.0 }))));
            }
            CsgKind::Sphere { r, .. } => {
                if !(r.value > 0.0) {
                    return None;
                }
                let q = at([0.0; 3]);
                let reach: [f64; 3] = std::array::from_fn(|i| r.value * (m[i][0] * m[i][0] + m[i][1] * m[i][1] + m[i][2] * m[i][2]).sqrt());
                join((std::array::from_fn(|i| q[i] - reach[i]), std::array::from_fn(|i| q[i] + reach[i])));
            }
            CsgKind::Cylinder { h, r1, r2, center, resolution } => {
                let (h, r1, r2) = (h.value, r1.value, r2.value);
                if !(h > 0.0 && r1 >= 0.0 && r2 >= 0.0 && r1 + r2 > 0.0) {
                    return None;
                }
                let z0 = if *center { -0.5 * h } else { 0.0 };
                if let Some(sides) = resolution.drawn_polygon(r1.max(r2)) {
                    // Built as its polygon: the box of its corners.
                    join(points_box(&mut drawn_prism(h, r1, r2, *center, sides).0.into_iter()));
                } else {
                    join(disc([0.0, 0.0, z0], r1));
                    join(disc([0.0, 0.0, z0 + h], r2));
                }
            }
            CsgKind::Polyhedron { points, faces } => {
                let used: BTreeSet<usize> = faces.iter().flatten().copied().collect();
                if used.is_empty() || used.iter().any(|&i| i >= points.len()) {
                    return None;
                }
                join(points_box(&mut used.iter().map(|&i| points[i])));
            }
            CsgKind::Surface { heights, center, .. } => join(points_box(&mut surface_mesh(heights.as_ref().ok()?, *center).0.into_iter())),
            CsgKind::Transform { matrix, .. } => {
                let inner: [[f64; 4]; 4] = std::array::from_fn(|i| std::array::from_fn(|j| (0..4).map(|k| m[i][k] * matrix[k][j]).sum()));
                join(exact_box(node.children.iter(), &inner)?);
            }
            CsgKind::Resize { size, auto } => {
                let (lo, hi) = exact_box(node.children.iter(), &IDENTITY)?;
                let scale = resize_scale(*size, *auto, lo, hi).unwrap_or([1.0; 3]);
                let inner: [[f64; 4]; 4] = std::array::from_fn(|i| std::array::from_fn(|j| if j < 3 { m[i][j] * scale[j] } else { m[i][j] }));
                join(exact_box(node.children.iter(), &inner)?);
            }
            CsgKind::Group | CsgKind::Union | CsgKind::Color { .. } | CsgKind::Render => join(exact_box(node.children.iter(), m)?),
            _ => return None,
        }
    }
    found
}

/// Whether the tree holds any object at all.
fn makes_object(node: &CsgNode) -> bool {
    match node.kind {
        CsgKind::Group | CsgKind::Union | CsgKind::Color { .. } | CsgKind::Render => node.children.iter().any(makes_object),
        _ => true,
    }
}

/// The program's only object, reached through groups, unions, colours and
/// renders that hold nothing else.
fn only_object(node: &CsgNode) -> Option<&CsgNode> {
    match node.kind {
        CsgKind::Group | CsgKind::Union | CsgKind::Color { .. } | CsgKind::Render => match node.children.as_slice() {
            [only] => only_object(only),
            _ => None,
        },
        _ => Some(node),
    }
}

/// Whether the program is a flat one: its first object is 2D. Solids after
/// it are left out, as OpenSCAD leaves them.
fn flat(root: &CsgNode) -> bool {
    first_dimension(root) == Some(2)
}

/// The dimension of the tree's first object, in program order; none for a
/// tree with no object.
fn first_dimension(node: &CsgNode) -> Option<u8> {
    own_dimension(node).or_else(|| node.children.iter().find_map(first_dimension))
}

/// The dimension of what `node` makes, where its kind settles it: 3 for a
/// solid (a 3D primitive, polyhedron, extrusion, mesh import or surface), 2
/// for a 2D shape (including what projection, offset, text or a drawing
/// import make); none for a node that is as its children are.
fn own_dimension(node: &CsgNode) -> Option<u8> {
    match &node.kind {
        CsgKind::Cube { .. }
        | CsgKind::Sphere { .. }
        | CsgKind::Cylinder { .. }
        | CsgKind::Polyhedron { .. }
        | CsgKind::LinearExtrude { .. }
        | CsgKind::RotateExtrude { .. }
        | CsgKind::Import { .. }
        | CsgKind::Surface { .. } => Some(3),
        CsgKind::Square { .. } | CsgKind::Circle { .. } | CsgKind::Polygon { .. } | CsgKind::Drawing { .. } | CsgKind::Text { .. } | CsgKind::Offset { .. } | CsgKind::Projection { .. } => Some(2),
        CsgKind::Unbuilt { name, .. } if name == "import" => Some(2),
        _ => None,
    }
}

/// A height map as OpenSCAD builds it, as closed triangles (each
/// counter-clockwise seen from outside): each cell four triangles meeting
/// at its centre, raised to the mean of its corners; a wall down each side
/// to the floor, two triangles under each step along it (where a rim
/// height lies on the floor the wall tapers to it); the floor, a fan from
/// its centre.
fn surface_mesh(h: &crate::openscad::Heights, center: bool) -> (Vec<[f64; 3]>, Vec<[usize; 3]>) {
    let (w, d) = (h.columns, h.rows.len());
    let (ox, oy) = if center { ((w - 1) as f64 / 2.0, (d - 1) as f64 / 2.0) } else { (0.0, 0.0) };
    let mut points = Vec::with_capacity(w * d + (w - 1) * (d - 1) + 2 * (w + d));
    for (y, row) in h.rows.iter().enumerate() {
        for (x, &z) in row.iter().enumerate() {
            points.push([x as f64 - ox, y as f64 - oy, z]);
        }
    }
    let at = |x: usize, y: usize| y * w + x;
    let mut triangles = Vec::with_capacity(4 * (w - 1) * (d - 1) + 6 * (w + d));
    for y in 0..d - 1 {
        for x in 0..w - 1 {
            let c = points.len();
            let z = (h.rows[y][x] + h.rows[y][x + 1] + h.rows[y + 1][x] + h.rows[y + 1][x + 1]) / 4.0;
            points.push([x as f64 + 0.5 - ox, y as f64 + 0.5 - oy, z]);
            let (a, b, e, f) = (at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y + 1));
            triangles.extend([[a, b, c], [b, e, c], [e, f, c], [f, a, c]]);
        }
    }
    // The rim, counter-clockwise seen from above, and the floor under it.
    let rim: Vec<usize> = (0..w - 1)
        .map(|x| at(x, 0))
        .chain((0..d - 1).map(|y| at(w - 1, y)))
        .chain((1..w).rev().map(|x| at(x, d - 1)))
        .chain((1..d).rev().map(|y| at(0, y)))
        .collect();
    let under: Vec<usize> = rim
        .iter()
        .map(|&t| {
            if points[t][2] <= h.floor {
                return t;
            }
            points.push([points[t][0], points[t][1], h.floor]);
            points.len() - 1
        })
        .collect();
    let middle = points.len();
    points.push([(w - 1) as f64 / 2.0 - ox, (d - 1) as f64 / 2.0 - oy, h.floor]);
    for i in 0..rim.len() {
        let j = (i + 1) % rim.len();
        let (t0, t1, f0, f1) = (rim[i], rim[j], under[i], under[j]);
        if f1 != t1 {
            triangles.push([f0, f1, t1]);
        }
        if f0 != t0 {
            triangles.push([f0, t1, t0]);
        }
        triangles.push([middle, f1, f0]);
    }
    (points, triangles)
}

/// The faces the Polyhedron feature would refuse, repaired where they touch one
/// another or have no area ([`openscad_polyhedron_touch`]), when what comes out
/// builds: `None` where the faces close as given, and on any doubt. Corners
/// listed apart at one place count as one.
fn mended_polyhedron(points: &[[f64; 3]], faces: &[Vec<usize>], file: &[usize], r: f64) -> Option<openscad_polyhedron_touch::Mended> {
    if faces_close(faces) && !openscad_polyhedron_touch::any_without_area(points, faces) {
        return None;
    }
    let mended = match welded_corners(points, faces, r) {
        Some((_, _, welds)) if welds.iter().any(|w| w.distance > 0.0) => return None,
        Some((kept, welded, _)) => openscad_polyhedron_touch::mend(&kept, &welded, file)?,
        None => openscad_polyhedron_touch::mend(points, faces, file)?,
    };
    let builds = match openscad_polyhedron::separate_parts(&mended.points, &mended.faces, r) {
        Some((parts, _)) => parts.iter().all(|part| built_polyhedron(&part.points, &part.faces).is_some()),
        None => built_polyhedron(&mended.points, &mended.faces).is_some(),
    };
    builds.then_some(mended)
}

/// The polyhedron and its volume, when it builds, validates and has the volume
/// its faces enclose.
fn built_polyhedron(points: &[[f64; 3]], faces: &[Vec<usize>]) -> Option<(crate::BrepSolid, f64)> {
    let corners: Vec<crate::Vec3> = points.iter().map(|p| crate::Vec3::new(p[0], p[1], p[2])).collect();
    let solid = crate::make_polyhedron_brep(&corners, faces).ok()?;
    let listed = openscad_polyhedron::volume6(points, faces, openscad_polyhedron::centre_of(points, faces)) / 6.0;
    let volume = crate::solid_mass_properties(&solid).ok()?.volume;
    (solid.validate().is_empty() && (volume - listed).abs() <= 1e-9 * listed).then_some((solid, volume))
}

/// Whether parts that touch only along an edge or at a point join into one
/// valid solid of their volumes together.
fn touching_parts_join(parts: &[openscad_polyhedron::Part]) -> bool {
    let Some(built) = parts.iter().map(|part| built_polyhedron(&part.points, &part.faces)).collect::<Option<Vec<_>>>() else { return false };
    let (solids, volumes): (Vec<_>, Vec<f64>) = built.into_iter().unzip();
    let all: f64 = volumes.iter().sum();
    super::features::common::union_solids_keeping(solids, &[])
        .is_ok_and(|solid| solid.validate().is_empty() && crate::solid_mass_properties(&solid).is_ok_and(|p| (p.volume - all).abs() <= 1e-9 * all))
}

/// Every edge of every face is met once by another face running the other
/// way, and no edge is used twice the same way.
fn faces_close(faces: &[Vec<usize>]) -> bool {
    let mut edges: HashMap<(usize, usize), i32> = HashMap::new();
    for face in faces {
        for k in 0..face.len() {
            let (a, b) = (face[k], face[(k + 1) % face.len()]);
            if a == b {
                return false;
            }
            let e = edges.entry((a, b)).or_insert(0);
            *e += 1;
            if *e > 1 {
                return false;
            }
        }
    }
    edges.keys().all(|&(a, b)| edges.get(&(b, a)) == Some(&1))
}

// ===========================================================================
// 3D maps
// ===========================================================================

fn determinant3(m: &Matrix) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

/// A map as translation · rotation · axis scale (a reflection as a negative x
/// scale), or `None` when it has no such form.
fn decompose(m: &Matrix) -> Option<Trs> {
    if m[3] != [0.0, 0.0, 0.0, 1.0] {
        return None;
    }
    let col = |j: usize| [m[0][j], m[1][j], m[2][j]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let cols = [col(0), col(1), col(2)];
    let mut scale = [0.0; 3];
    for j in 0..3 {
        scale[j] = dot(cols[j], cols[j]).sqrt();
        if scale[j] == 0.0 {
            return None;
        }
    }
    for i in 0..3 {
        for j in i + 1..3 {
            if dot(cols[i], cols[j]).abs() > 1e-12 * scale[i] * scale[j] {
                return None;
            }
        }
    }
    if determinant3(m) < 0.0 {
        scale[0] = -scale[0];
    }
    let mut rotation = [[0.0; 3]; 3];
    for j in 0..3 {
        for i in 0..3 {
            rotation[j][i] = snap(cols[j][i] / scale[j]);
        }
    }
    Some(Trs { position: [m[0][3], m[1][3], m[2][3]], rotation, scale })
}

/// Whether the corners `faces` use all lie in one plane (or line, or point),
/// to rounding.
fn flat_corners(points: &[[f64; 3]], faces: &[Vec<usize>]) -> bool {
    let used: Vec<crate::Vec3> = faces.iter().flatten().filter_map(|&i| points.get(i)).map(|p| crate::Vec3::new(p[0], p[1], p[2])).collect();
    let Some(&a) = used.first() else { return true };
    let farthest = |from: &dyn Fn(crate::Vec3) -> f64| used.iter().copied().max_by(|p, q| from(*p).total_cmp(&from(*q))).unwrap_or(a);
    let b = farthest(&|p| p.sub(a).length());
    let size = b.sub(a).length();
    let reach = used.iter().fold(0.0f64, |m, p| m.max(p.x.abs()).max(p.y.abs()).max(p.z.abs()));
    let rounding = 1e-12 * size + 64.0 * f64::EPSILON * reach;
    let off_line = |p: crate::Vec3| p.sub(a).cross(b.sub(a)).length();
    let normal = farthest(&off_line).sub(a).cross(b.sub(a));
    let length = normal.length();
    length <= rounding * size || used.iter().all(|p| p.sub(a).dot(normal).abs() <= rounding * length)
}

/// Any map that keeps volume apart from flat as a rotation and then a
/// translation · rotation · axis scale (its singular value decomposition): the
/// form of a shear, which has no single one. Rotations of one pair of columns
/// at a time (Jacobi) bring the columns square to each other.
fn sheared(m: &Matrix) -> Option<(Trs, Trs)> {
    let mut a = *m;
    let mut v = IDENTITY;
    for _ in 0..60 {
        if let Some(rest) = decompose(&a) {
            let rotation = std::array::from_fn(|j| std::array::from_fn(|i| snap(v[j][i])));
            return Some((Trs { position: [0.0; 3], rotation, scale: [1.0; 3] }, rest));
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            let dot = |i: usize, j: usize| (0..3).map(|k| a[k][i] * a[k][j]).sum::<f64>();
            let (pp, qq, pq) = (dot(p, p), dot(q, q), dot(p, q));
            if pq == 0.0 {
                continue;
            }
            let half = (qq - pp) / (2.0 * pq);
            let t = half.signum() / (half.abs() + half.hypot(1.0));
            let c = 1.0 / t.hypot(1.0);
            let turn = |x: &mut [f64; 4]| (x[p], x[q]) = (c * x[p] - c * t * x[q], c * t * x[p] + c * x[q]);
            a.iter_mut().take(3).for_each(turn);
            v.iter_mut().take(3).for_each(turn);
        }
    }
    None
}

/// Rounding noise near 0 and ±1 removed.
fn snap(v: f64) -> f64 {
    for t in [-1.0, 0.0, 1.0] {
        if (v - t).abs() < 1e-15 {
            return t;
        }
    }
    v
}

/// The pipeline's `transform` param (Euler angles of R = Rx·Ry·Rz, degrees).
fn trs_json(t: &Trs) -> Value {
    // r[i][j] = row i, column j.
    let r = |i: usize, j: usize| t.rotation[j][i];
    // Row 0 is (cos b cos c, -cos b sin c, sin b). With cos b = 0 only a + c
    // or a - c is told, so c is taken as 0.
    let across = r(0, 0).hypot(r(0, 1));
    let b = r(0, 2).atan2(across);
    let c = if across == 0.0 { 0.0 } else { (-r(0, 1)).atan2(r(0, 0)) };
    // R turned back by c is Rx Ry, whose y column is (0, cos a, sin a). Read
    // so, a makes up for what c leaves out where cos b is next to nothing.
    let (sin_c, cos_c) = c.sin_cos();
    let y = |i: usize| sin_c * r(i, 0) + cos_c * r(i, 1);
    let a = y(2).atan2(y(1));
    let degrees = |x: f64| {
        let d = x.to_degrees();
        let whole = d.round();
        if (d - whole).abs() < 1e-12 {
            whole + 0.0
        } else {
            d
        }
    };
    json!({ "position": t.position, "rotationEuler": [degrees(a), degrees(b), degrees(c)], "scale": t.scale })
}

// ===========================================================================
// 2D shapes
// ===========================================================================

type Affine2 = [[f64; 3]; 2];

const AFFINE2_IDENTITY: Affine2 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]];

fn apply2(a: &Affine2, p: [f64; 2]) -> [f64; 2] {
    [a[0][0] * p[0] + a[0][1] * p[1] + a[0][2], a[1][0] * p[0] + a[1][1] * p[1] + a[1][2]]
}

fn linear2(a: &Affine2, v: [f64; 2]) -> [f64; 2] {
    [a[0][0] * v[0] + a[0][1] * v[1], a[1][0] * v[0] + a[1][1] * v[1]]
}

fn compose2(a: &Affine2, b: &Affine2) -> Affine2 {
    let mut m = [[0.0; 3]; 2];
    for i in 0..2 {
        for j in 0..3 {
            m[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + if j == 2 { a[i][2] } else { 0.0 };
        }
    }
    m
}

fn dot2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

pub(super) fn area2(ring: &[[f64; 2]]) -> f64 {
    let n = ring.len();
    (0..n).map(|k| ring[k][0] * ring[(k + 1) % n][1] - ring[(k + 1) % n][0] * ring[k][1]).sum::<f64>() / 2.0
}

/// Where OpenSCAD counts the sides of a node's 2D outline from, and the
/// product of its maps' determinants. A `square()` or `circle()` alone keeps
/// its corners in their order (mirrored, by a rule not known); an outline that
/// is joined, cut, offset or drawn by points is counted from its lowest point.
fn counted_from(node: &CsgNode) -> (super::openscad_twist::Count, f64) {
    use super::openscad_twist::Count;
    // A block of nothing counts as a shape beside another or not, by how the program writes it.
    fn empty(node: &CsgNode) -> bool {
        matches!(node.kind, CsgKind::Group) && node.children.iter().all(empty)
    }
    match (&node.kind, &node.children[..]) {
        (CsgKind::Square { .. } | CsgKind::Circle { .. }, _) => (Count::First, 1.0),
        (CsgKind::Polygon { .. } | CsgKind::Offset { .. } | CsgKind::Fill | CsgKind::Projection { .. }, _) => (Count::Lowest, 1.0),
        (CsgKind::Transform { .. } | CsgKind::Color { .. } | CsgKind::Group | CsgKind::Union | CsgKind::Difference | CsgKind::Intersection | CsgKind::Render | CsgKind::LinearExtrude { .. }, children) => match children {
            [child] => {
                let (count, turned) = counted_from(child);
                let own = if let CsgKind::Transform { matrix: m, .. } = &node.kind { m[0][0] * m[1][1] - m[0][1] * m[1][0] } else { 1.0 };
                (count, own * turned)
            }
            _ if children.iter().any(empty) => (Count::Unknown, 1.0),
            _ => (Count::Lowest, 1.0),
        },
        _ => (Count::Unknown, 1.0),
    }
}

/// The corners of a loop of straight sides.
fn straight_ring(l: &Loop2) -> Option<Vec<[f64; 2]>> {
    match &l.curve {
        Curve2::Polygon(ring) => Some(ring.clone()),
        Curve2::Path(path) => path.iter().map(|g| matches!(g, DrawingSegment::Line { .. }).then(|| g.start())).collect(),
        Curve2::Circle { .. } | Curve2::Ellipse { .. } => None,
    }
}

#[derive(Clone, Debug)]
enum Curve2 {
    Polygon(Vec<[f64; 2]>),
    Circle { center: [f64; 2], radius: f64 },
    /// Centre plus conjugate semi-axes.
    Ellipse { center: [f64; 2], u: [f64; 2], v: [f64; 2] },
    /// Lines, circular arcs and cubic Béziers end to end (a drawing's
    /// outline); joined segments share their joint exactly.
    Path(Vec<DrawingSegment>),
}

/// A leaf's parameters as terms, when no transform moved it inside its sketch.
#[derive(Clone, Debug)]
enum Symbolic {
    Square { w: Term, h: Term, center: bool },
    /// A circle, centred at the origin or moved along x by `x`.
    Circle { r: Term, x: Option<Term> },
}

#[derive(Clone, Debug)]
struct Loop2 {
    curve: Curve2,
    symbolic: Option<Symbolic>,
}

#[derive(Clone, Debug)]
enum Shape2 {
    Loop(Loop2),
    /// A polygon's paths, filled even-odd.
    EvenOdd(Vec<Loop2>),
    Union(Vec<Shape2>),
    Difference(Vec<Shape2>),
    Intersection(Vec<Shape2>),
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Relation {
    Disjoint,
    /// The first lies strictly inside the second.
    Inside,
    /// The second lies strictly inside the first.
    Contains,
    /// The boundaries meet, or the test cannot tell.
    Meets,
}

impl Shape2 {
    fn call(&self) -> &'static str {
        match self {
            Shape2::Loop(l) => match l.curve {
                Curve2::Polygon(_) | Curve2::Path(_) => "polygon",
                _ => "circle",
            },
            Shape2::EvenOdd(_) => "polygon",
            Shape2::Union(_) => "union",
            Shape2::Difference(_) => "difference",
            Shape2::Intersection(_) => "intersection",
        }
    }

    fn x_range(&self) -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        self.each_loop(&mut |l| {
            let (a, b) = l.bbox();
            lo = lo.min(a[0]);
            hi = hi.max(b[0]);
        });
        (lo, hi)
    }

    /// Whether the shape's operands lie on both sides of x = 0, beyond round-off.
    fn crosses_axis(&self) -> bool {
        let (lo, hi) = self.x_range();
        let least = 1e-12 * lo.abs().max(hi.abs()).max(1.0);
        lo < -least && hi > least
    }

    /// Whether a difference or an intersection is in the shape.
    fn cuts(&self) -> bool {
        match self {
            Shape2::Loop(_) | Shape2::EvenOdd(_) => false,
            Shape2::Union(parts) => parts.iter().any(Shape2::cuts),
            Shape2::Difference(_) | Shape2::Intersection(_) => true,
        }
    }

    /// The shape with its expressions left out: plain numbers.
    fn numeric(&self) -> Shape2 {
        let plain = |l: &Loop2| Loop2 { curve: l.curve.clone(), symbolic: None };
        match self {
            Shape2::Loop(l) => Shape2::Loop(plain(l)),
            Shape2::EvenOdd(loops) => Shape2::EvenOdd(loops.iter().map(plain).collect()),
            Shape2::Union(parts) => Shape2::Union(parts.iter().map(Shape2::numeric).collect()),
            Shape2::Difference(parts) => Shape2::Difference(parts.iter().map(Shape2::numeric).collect()),
            Shape2::Intersection(parts) => Shape2::Intersection(parts.iter().map(Shape2::numeric).collect()),
        }
    }

    fn each_loop(&self, f: &mut dyn FnMut(&Loop2)) {
        match self {
            Shape2::Loop(l) => f(l),
            Shape2::EvenOdd(loops) => loops.iter().for_each(|l| f(l)),
            Shape2::Union(parts) | Shape2::Difference(parts) | Shape2::Intersection(parts) => {
                parts.iter().for_each(|p| p.each_loop(f))
            }
        }
    }

    /// The shape as groups that lie apart, each the union of those of its
    /// parts whose boxes overlap or touch one another. A group is joined by
    /// halves: one Boolean of many tools costs their number times the size of
    /// what they are joined to.
    fn groups_apart(self) -> Vec<Shape2> {
        fn parts_of(shape: Shape2, out: &mut Vec<Shape2>) {
            match shape {
                Shape2::Union(parts) => parts.into_iter().for_each(|p| parts_of(p, out)),
                part => out.push(part),
            }
        }
        let mut parts = Vec::new();
        parts_of(self, &mut parts);
        let boxes: Vec<([f64; 2], [f64; 2])> = parts
            .iter()
            .map(|part| {
                let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                part.each_loop(&mut |l| {
                    let (a, b) = l.bbox();
                    for k in 0..2 {
                        lo[k] = lo[k].min(a[k]);
                        hi[k] = hi[k].max(b[k]);
                    }
                });
                (lo, hi)
            })
            .collect();
        // Nearer than the kernel tells points apart counts as touching.
        let near = 1e-6 * boxes.iter().flat_map(|(lo, hi)| lo.iter().chain(hi)).fold(1.0f64, |m, c| m.max(c.abs()));
        let mut group: Vec<usize> = (0..parts.len()).collect();
        fn first(group: &mut [usize], mut i: usize) -> usize {
            while group[i] != i {
                group[i] = group[group[i]];
                i = group[i];
            }
            i
        }
        for i in 0..parts.len() {
            for j in 0..i {
                let ((alo, ahi), (blo, bhi)) = (boxes[i], boxes[j]);
                if (0..2).all(|k| alo[k] <= bhi[k] + near && blo[k] <= ahi[k] + near) {
                    let (a, b) = (first(&mut group, i), first(&mut group, j));
                    group[a.max(b)] = a.min(b);
                }
            }
        }
        type Placed = (Shape2, [f64; 2]);
        fn by_halves(mut parts: Vec<Placed>) -> Shape2 {
            if parts.len() <= 2 {
                let mut parts: Vec<Shape2> = parts.into_iter().map(|(part, _)| part).collect();
                return if parts.len() == 1 { parts.remove(0) } else { Shape2::Union(parts) };
            }
            let reach = |k: usize| {
                let (lo, hi) = parts.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), (_, c)| (lo.min(c[k]), hi.max(c[k])));
                hi - lo
            };
            let k = usize::from(reach(1) > reach(0));
            parts.sort_by(|a, b| a.1[k].total_cmp(&b.1[k]));
            let rest = parts.split_off(parts.len() / 2);
            Shape2::Union(vec![by_halves(parts), by_halves(rest)])
        }
        let mut groups: BTreeMap<usize, Vec<Placed>> = BTreeMap::new();
        for (i, part) in parts.into_iter().enumerate() {
            let (lo, hi) = boxes[i];
            groups.entry(first(&mut group, i)).or_default().push((part, [0.5 * (lo[0] + hi[0]), 0.5 * (lo[1] + hi[1])]));
        }
        groups.into_values().map(by_halves).collect()
    }

    /// The loops of one sketch whose even-odd fill is exactly this shape, when
    /// there is one: no two loops meet.
    fn single_sketch(&self) -> Option<Vec<Loop2>> {
        match self {
            Shape2::Loop(l) => Some(vec![l.clone()]),
            Shape2::EvenOdd(loops) => {
                for i in 0..loops.len() {
                    for j in i + 1..loops.len() {
                        if relation(&loops[i], &loops[j]) == Relation::Meets {
                            return None;
                        }
                    }
                }
                Some(loops.clone())
            }
            Shape2::Union(parts) => {
                let groups: Vec<Vec<Loop2>> = parts.iter().map(Shape2::single_sketch).collect::<Option<_>>()?;
                for i in 0..groups.len() {
                    for j in i + 1..groups.len() {
                        for a in &groups[i] {
                            for b in &groups[j] {
                                if relation(a, b) != Relation::Disjoint {
                                    return None;
                                }
                            }
                        }
                    }
                }
                Some(groups.into_iter().flatten().collect())
            }
            Shape2::Difference(parts) => {
                let Shape2::Loop(outer) = &parts[0] else { return None };
                let mut holes: Vec<Loop2> = Vec::new();
                for part in &parts[1..] {
                    let Shape2::Loop(hole) = part else { return None };
                    if relation(hole, outer) != Relation::Inside {
                        return None;
                    }
                    if holes.iter().any(|h| relation(h, hole) != Relation::Disjoint) {
                        return None;
                    }
                    holes.push(hole.clone());
                }
                let mut loops = vec![outer.clone()];
                loops.extend(holes);
                Some(loops)
            }
            Shape2::Intersection(_) => None,
        }
    }
}

impl Loop2 {
    /// The loop scaled by `factor` along x and y about the origin; its
    /// parameters are then numbers.
    fn scaled(&self, factor: [f64; 2]) -> Loop2 {
        let at = |p: [f64; 2]| [p[0] * factor[0], p[1] * factor[1]];
        let curve = match &self.curve {
            Curve2::Polygon(p) => Curve2::Polygon(p.iter().map(|&q| at(q)).collect()),
            Curve2::Circle { center, radius } if factor[0] == factor[1] => {
                Curve2::Circle { center: at(*center), radius: radius * factor[0] }
            }
            Curve2::Circle { center, radius } => Curve2::Ellipse { center: at(*center), u: [radius * factor[0], 0.0], v: [0.0, radius * factor[1]] },
            Curve2::Ellipse { center, u, v } => Curve2::Ellipse { center: at(*center), u: at(*u), v: at(*v) },
            Curve2::Path(segments) => Curve2::Path(
                segments
                    .iter()
                    .map(|g| g.moved(at, at, (factor[0] == factor[1]).then_some(factor[0])))
                    .collect(),
            ),
        };
        Loop2 { curve, symbolic: None }
    }

    fn bbox(&self) -> ([f64; 2], [f64; 2]) {
        match &self.curve {
            Curve2::Polygon(p) => {
                let mut lo = [f64::INFINITY; 2];
                let mut hi = [f64::NEG_INFINITY; 2];
                for q in p {
                    for k in 0..2 {
                        lo[k] = lo[k].min(q[k]);
                        hi[k] = hi[k].max(q[k]);
                    }
                }
                (lo, hi)
            }
            Curve2::Circle { center, radius } => {
                ([center[0] - radius, center[1] - radius], [center[0] + radius, center[1] + radius])
            }
            Curve2::Ellipse { center, u, v } => {
                let ex = (u[0] * u[0] + v[0] * v[0]).sqrt();
                let ey = (u[1] * u[1] + v[1] * v[1]).sqrt();
                ([center[0] - ex, center[1] - ey], [center[0] + ex, center[1] + ey])
            }
            Curve2::Path(segments) => {
                let mut lo = [f64::INFINITY; 2];
                let mut hi = [f64::NEG_INFINITY; 2];
                let mut take = |q: [f64; 2]| {
                    for k in 0..2 {
                        lo[k] = lo[k].min(q[k]);
                        hi[k] = hi[k].max(q[k]);
                    }
                };
                for g in segments {
                    take(g.start());
                    take(g.end());
                    match *g {
                        DrawingSegment::Arc { center, radius, a, b } => {
                            // The arc's extremes along each axis that it sweeps through.
                            for (k, axis) in [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]].into_iter().enumerate() {
                                if arc_sweeps(center, a, b, k as f64 * FRAC_PI_2) {
                                    take([center[0] + radius * axis[0], center[1] + radius * axis[1]]);
                                }
                            }
                        }
                        // The cubic's extremes, where its derivative along an axis is zero.
                        DrawingSegment::Cubic { p } => {
                            for k in 0..2 {
                                for t in cubic_turns(p, k) {
                                    take(cubic_at(&p, t));
                                }
                            }
                        }
                        DrawingSegment::EllipseArc { center, u, v, a, b } => {
                            for t in ellipse_arc_turns(center, u, v, a, b, [0, 1]) {
                                take(ellipse_point(center, u, v, t));
                            }
                        }
                        DrawingSegment::Line { .. } => {}
                    }
                }
                (lo, hi)
            }
        }
    }

    fn size(&self) -> f64 {
        let (lo, hi) = self.bbox();
        (hi[0] - lo[0]).max(hi[1] - lo[1]).max(lo[0].abs()).max(lo[1].abs()).max(1.0)
    }

    /// A point strictly on the loop.
    fn sample(&self) -> [f64; 2] {
        match &self.curve {
            Curve2::Polygon(p) => p[0],
            Curve2::Circle { center, radius } => [center[0] + radius, center[1]],
            Curve2::Ellipse { center, u, .. } => [center[0] + u[0], center[1] + u[1]],
            Curve2::Path(segments) => segments[0].start(),
        }
    }

    /// Whether `p` (not on the boundary) lies inside.
    fn contains(&self, p: [f64; 2]) -> bool {
        match &self.curve {
            Curve2::Polygon(ring) => {
                let mut inside = false;
                let n = ring.len();
                for k in 0..n {
                    let (a, b) = (ring[k], ring[(k + 1) % n]);
                    if (a[1] > p[1]) != (b[1] > p[1]) {
                        let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
                        if p[0] < x {
                            inside = !inside;
                        }
                    }
                }
                inside
            }
            Curve2::Circle { center, radius } => {
                let d = [p[0] - center[0], p[1] - center[1]];
                dot2(d, d) < radius * radius
            }
            Curve2::Ellipse { .. } => false,
            Curve2::Path(segments) => {
                // Crossings of the ray from p toward +x, each edge counted
                // half-open by its ends' heights; an arc is split at its top
                // and bottom into pieces that rise or fall throughout.
                let mut inside = false;
                let mut cross = |a: [f64; 2], b: [f64; 2], x_at: &dyn Fn() -> f64| {
                    if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < x_at() {
                        inside = !inside;
                    }
                };
                for g in segments {
                    match *g {
                        DrawingSegment::Line { a, b } => cross(a, b, &|| a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])),
                        DrawingSegment::Arc { center, radius, a, b } => {
                            let mut cuts = vec![a];
                            let (t0, sweep) = arc_angles(center, a, b);
                            for t in [FRAC_PI_2, 3.0 * FRAC_PI_2] {
                                let d = (t - t0).rem_euclid(TAU);
                                if d > 0.0 && d < sweep {
                                    cuts.push([center[0] + radius * t.cos(), center[1] + radius * t.sin()]);
                                }
                            }
                            cuts.sort_by(|x, y| {
                                let at = |q: [f64; 2]| ((q[1] - center[1]).atan2(q[0] - center[0]) - t0).rem_euclid(TAU);
                                at(*x).total_cmp(&at(*y))
                            });
                            cuts.push(b);
                            for w in cuts.windows(2) {
                                let (s, e) = (w[0], w[1]);
                                // Right half (x past the centre) or left, by the piece's middle.
                                let right = s[0] + e[0] >= 2.0 * center[0];
                                let x_at = || {
                                    let dy = p[1] - center[1];
                                    let dx = (radius * radius - dy * dy).max(0.0).sqrt();
                                    if right { center[0] + dx } else { center[0] - dx }
                                };
                                cross(s, e, &x_at);
                            }
                        }
                        DrawingSegment::Cubic { p: c } => {
                            // Pieces between the turns in y rise or fall
                            // throughout; each crossing is found by halving.
                            let mut cuts = vec![0.0];
                            cuts.extend(cubic_turns(c, 1));
                            cuts.push(1.0);
                            for w in cuts.windows(2) {
                                let (t0, t1) = (w[0], w[1]);
                                let x_at = || {
                                    let (mut lo, mut hi) = (t0, t1);
                                    let rising = cubic_at(&c, t1)[1] > cubic_at(&c, t0)[1];
                                    for _ in 0..80 {
                                        let mid = 0.5 * (lo + hi);
                                        if (cubic_at(&c, mid)[1] < p[1]) == rising { lo = mid } else { hi = mid }
                                    }
                                    cubic_at(&c, 0.5 * (lo + hi))[0]
                                };
                                cross(cubic_at(&c, t0), cubic_at(&c, t1), &x_at);
                            }
                        }
                        DrawingSegment::EllipseArc { center, u, v, a, b } => {
                            // Pieces between the turns in y rise or fall
                            // throughout; each crossing is found by halving.
                            let (t0, sweep) = ellipse_arc_span(center, u, v, a, b);
                            let mut cuts = vec![t0];
                            cuts.extend(ellipse_arc_turns(center, u, v, a, b, [1]));
                            cuts.push(t0 + sweep);
                            let at = |t: f64| ellipse_point(center, u, v, t);
                            for w in cuts.windows(2) {
                                let (t0, t1) = (w[0], w[1]);
                                let x_at = || {
                                    let (mut lo, mut hi) = (t0, t1);
                                    let rising = at(t1)[1] > at(t0)[1];
                                    for _ in 0..80 {
                                        let mid = 0.5 * (lo + hi);
                                        if (at(mid)[1] < p[1]) == rising { lo = mid } else { hi = mid }
                                    }
                                    at(0.5 * (lo + hi))[0]
                                };
                                let (s, e) = (if t0 == cuts[0] { a } else { at(t0) }, if t1 == t0 + sweep { b } else { at(t1) });
                                cross(s, e, &x_at);
                            }
                        }
                    }
                }
                inside
            }
        }
    }
}

/// An arc's start angle and its counter-clockwise sweep in (0, 2π].
fn arc_angles(center: [f64; 2], a: [f64; 2], b: [f64; 2]) -> (f64, f64) {
    let t0 = (a[1] - center[1]).atan2(a[0] - center[0]);
    let t1 = (b[1] - center[1]).atan2(b[0] - center[0]);
    let sweep = (t1 - t0).rem_euclid(TAU);
    (t0, if sweep == 0.0 { TAU } else { sweep })
}

/// The parameters, in order along the elliptical arc and inside it, where
/// its coordinates `axes` turn (their derivative is zero), measured from the
/// arc's start parameter on.
fn ellipse_arc_turns(center: [f64; 2], u: [f64; 2], v: [f64; 2], a: [f64; 2], b: [f64; 2], axes: impl IntoIterator<Item = usize>) -> Vec<f64> {
    let (t0, sweep) = ellipse_arc_span(center, u, v, a, b);
    let mut turns = Vec::new();
    for k in axes {
        // u_k cos t + v_k sin t turns where tan t = v_k / u_k.
        let base = v[k].atan2(u[k]);
        for t in [base, base + std::f64::consts::PI] {
            let d = (t - t0).rem_euclid(TAU);
            if d > 0.0 && d < sweep {
                turns.push(t0 + d);
            }
        }
    }
    turns.sort_by(f64::total_cmp);
    turns
}

/// Whether the arc from `a` to `b` counter-clockwise about `center` passes
/// the direction at angle `t` (its ends included).
fn arc_sweeps(center: [f64; 2], a: [f64; 2], b: [f64; 2], t: f64) -> bool {
    let (t0, sweep) = arc_angles(center, a, b);
    (t - t0).rem_euclid(TAU) <= sweep
}

/// A loop less a wider one with holes in it, all inside the loop: the holes.
/// So a shape turned inside out in a plate of any size and back is left as it
/// is, with no cut of the plate.
fn holes_left(parts: &[Shape2]) -> Option<Shape2> {
    let [Shape2::Loop(plate), wider] = parts else { return None };
    let mut loops = wider.single_sketch()?;
    let around = loops.iter().position(|l| relation(plate, l) == Relation::Inside)?;
    loops.swap_remove(around);
    (!loops.is_empty() && loops.iter().all(|l| relation(l, plate) == Relation::Inside)).then(|| Shape2::EvenOdd(loops))
}

/// A drawing's regions as a 2D shape moved by `at`: each region's loops fill
/// even-odd, and the regions unite.
fn regions_shape(regions: &[Vec<DrawingLoop>], at: &Affine2) -> Result<Option<Shape2>, String> {
    let mut parts = Vec::new();
    for region in regions {
        let mut out = Vec::new();
        for l in region {
            out.push(Loop2 { curve: drawing_curve(l, at)?, symbolic: None });
        }
        match out.len() {
            0 => {}
            1 => parts.extend(out.pop().map(Shape2::Loop)),
            _ => parts.push(Shape2::EvenOdd(out)),
        }
    }
    Ok(match parts.len() {
        0 => None,
        1 => parts.pop(),
        _ => Some(Shape2::Union(parts)),
    })
}

/// A drawing's loop as a 2D curve, moved by the 2D transforms above it. A
/// loop of lines alone is a polygon. An arc stays an arc under a move, a
/// turn, an even scale or a mirror (which turns it clockwise, so its ends
/// swap); an uneven scale or a shear makes it the elliptical arc it is
/// mapped to. A Bézier and an elliptical arc are moved exactly by any of them.
fn drawing_curve(l: &DrawingLoop, at: &Affine2) -> Result<Curve2, String> {
    let (u, v) = (linear2(at, [1.0, 0.0]), linear2(at, [0.0, 1.0]));
    let similar = same_number(dot2(u, u), dot2(v, v)) && dot2(u, v).abs() <= 1e-12 * dot2(u, u);
    let scale = dot2(u, u).sqrt();
    let mirrored = u[0] * v[1] - u[1] * v[0] < 0.0;
    Ok(match l {
        DrawingLoop::Circle { center, radius } if similar => Curve2::Circle { center: apply2(at, *center), radius: radius * scale },
        DrawingLoop::Circle { center, radius } => {
            Curve2::Ellipse { center: apply2(at, *center), u: linear2(at, [*radius, 0.0]), v: linear2(at, [0.0, *radius]) }
        }
        DrawingLoop::Ellipse { center, u, v } => Curve2::Ellipse { center: apply2(at, *center), u: linear2(at, *u), v: linear2(at, *v) },
        DrawingLoop::Path(segments) if segments.iter().all(|g| matches!(g, DrawingSegment::Line { .. })) => {
            // Walk the loop from segment 0's end that segment 1 does not
            // share; each segment then runs from where the last one ended.
            let shares = |p: [f64; 2]| segments.len() > 1 && (segments[1].start() == p || segments[1].end() == p);
            let mut here = if shares(segments[0].end()) { segments[0].start() } else { segments[0].end() };
            let mut ring: Vec<[f64; 2]> = Vec::with_capacity(segments.len());
            for g in segments {
                ring.push(apply2(at, here));
                here = if g.start() == here { g.end() } else { g.start() };
            }
            if self_intersects(&ring) {
                return Err("an outline crosses itself".into());
            }
            if ring.len() < 3 || area2(&ring) == 0.0 {
                return Err("an outline encloses nothing".into());
            }
            Curve2::Polygon(ring)
        }
        DrawingLoop::Path(segments) => {
            let segments: Vec<DrawingSegment> = segments
                .iter()
                .map(|g| match *g {
                    DrawingSegment::Arc { center, radius, a, b } if similar && mirrored => DrawingSegment::Arc { center, radius, a: b, b: a },
                    g => g,
                })
                .map(|g| g.moved(|p| apply2(at, p), |v| linear2(at, v), similar.then_some(scale)))
                .collect();
            let curve = Curve2::Path(segments);
            let size = Loop2 { curve: curve.clone(), symbolic: None }.size();
            let Curve2::Path(segments) = &curve else { unreachable!() };
            if path_crosses_itself(segments, 1e-12 * size) {
                return Err("an outline crosses itself".into());
            }
            curve
        }
    })
}

/// The points and circles a shape's outlines are written with. A cut computes
/// its outlines, so what it leaves of them comes back off by a last digit.
struct Written {
    points: Vec<[f64; 2]>,
    circles: Vec<([f64; 2], f64)>,
    /// Nearer than this is the same.
    near: f64,
}

impl Written {
    fn of(shape: &Shape2) -> Written {
        let (mut points, mut circles) = (Vec::new(), Vec::new());
        shape.each_loop(&mut |l| match &l.curve {
            Curve2::Polygon(ring) => points.extend(ring),
            Curve2::Circle { center, radius } => circles.push((*center, *radius)),
            Curve2::Ellipse { .. } => {}
            Curve2::Path(segments) => {
                for g in segments {
                    points.extend([g.start(), g.end()]);
                    if let DrawingSegment::Arc { center, radius, .. } = g {
                        circles.push((*center, *radius));
                    }
                }
            }
        });
        points.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let size = points.iter().flatten().chain(circles.iter().flat_map(|(c, r)| c.iter().chain([r]))).fold(1.0f64, |m, c| m.max(c.abs()));
        Written { points, circles, near: 1e-9 * size }
    }

    fn point(&self, p: [f64; 2]) -> [f64; 2] {
        let from = self.points.partition_point(|q| q[0] < p[0] - self.near);
        self.points[from..].iter().take_while(|q| q[0] <= p[0] + self.near).find(|q| distance2(**q, p) <= self.near).copied().unwrap_or(p)
    }

    fn circle(&self, center: [f64; 2], radius: f64) -> ([f64; 2], f64) {
        self.circles.iter().find(|(c, r)| distance2(*c, center) <= self.near && (r - radius).abs() <= self.near).copied().unwrap_or((center, radius))
    }

    /// The outline with what the program wrote put back, and arcs that make up
    /// one whole circle that circle.
    fn restored(&self, l: DrawingLoop) -> DrawingLoop {
        let segments = match l {
            DrawingLoop::Circle { center, radius } => {
                let (center, radius) = self.circle(center, radius);
                return DrawingLoop::Circle { center, radius };
            }
            DrawingLoop::Path(segments) => segments,
            l => return l,
        };
        let segments: Vec<DrawingSegment> = segments
            .into_iter()
            .map(|g| {
                let g = g.with_ends(self.point(g.start()), self.point(g.end()));
                match g {
                    DrawingSegment::Arc { center, radius, a, b } => {
                        let (center, radius) = self.circle(center, radius);
                        DrawingSegment::Arc { center, radius, a, b }
                    }
                    g => g,
                }
            })
            .collect();
        if let DrawingSegment::Arc { center, radius, .. } = segments[0] {
            // The outline does not cross itself: arcs of one circle end to end
            // go once round it.
            let one = |g: &DrawingSegment| matches!(*g, DrawingSegment::Arc { center: c, radius: r, .. } if distance2(c, center) <= self.near && (r - radius).abs() <= self.near);
            if segments.iter().all(one) {
                return DrawingLoop::Circle { center, radius };
            }
        }
        DrawingLoop::Path(segments)
    }
}

/// Regions with every outline that comes back to one of its own points taken
/// apart there: a hole that touches its outline is a hole, a part that hangs
/// on by a point a region of its own. The rest are left as they are.
fn touching_apart(regions: Vec<Vec<DrawingLoop>>) -> Result<Vec<Vec<DrawingLoop>>, String> {
    let mut out = Vec::with_capacity(regions.len());
    for region in regions {
        let rings: Vec<Vec<Ring>> = region.iter().map(|l| if let DrawingLoop::Path(g) = l { rings_of(g) } else { Vec::new() }).collect();
        if rings.iter().all(|r| r.len() < 2) {
            out.push(region);
            continue;
        }
        // An outline and what turns with it bound material, the rest holes.
        let turn = |rings: &[Ring]| rings.iter().map(ring_area).sum::<f64>() > 0.0;
        let (mut outlines, mut holes) = (Vec::new(), Vec::new());
        for (k, (l, rings)) in region.into_iter().zip(rings).enumerate() {
            if rings.len() < 2 {
                if k == 0 { outlines.push(vec![l]) } else { holes.push(l) }
                continue;
            }
            let whole = turn(&rings);
            for ring in rings {
                let bounds = (turn(std::slice::from_ref(&ring)) == whole) == (k == 0);
                let l = DrawingLoop::Path(ring.segments);
                if bounds { outlines.push(vec![l]) } else { holes.push(l) }
            }
        }
        if outlines.len() == 1 {
            outlines[0].extend(holes);
        } else {
            let bounds = outlines.iter().map(|o| Ok(Loop2 { curve: drawing_curve(&o[0], &AFFINE2_IDENTITY)?, symbolic: None })).collect::<Result<Vec<_>, String>>()?;
            for hole in holes {
                let p = match &hole {
                    DrawingLoop::Path(ring) => segment_middle(&ring[0]),
                    DrawingLoop::Circle { center, .. } | DrawingLoop::Ellipse { center, .. } => *center,
                };
                let around = (0..bounds.len()).filter(|&i| bounds[i].contains(p)).min_by(|&i, &j| bounds[i].size().total_cmp(&bounds[j].size()));
                outlines[around.ok_or("a hole lies in none of the parts its outline falls into")?].push(hole);
            }
        }
        out.extend(outlines);
    }
    Ok(out)
}

/// Segments end to end, walked from `from` back to it.
struct Ring {
    from: [f64; 2],
    segments: Vec<DrawingSegment>,
}

/// The rings a closed run of segments falls into at the points it comes back
/// to, each walked the way the run is; one ring, or none, when it never does.
fn rings_of(segments: &[DrawingSegment]) -> Vec<Ring> {
    let shares = |p: [f64; 2]| segments.len() > 1 && (segments[1].start() == p || segments[1].end() == p);
    let begin = if shares(segments[0].end()) { segments[0].start() } else { segments[0].end() };
    let size = segments.iter().flat_map(|g| [g.start(), g.end()]).fold(1.0f64, |m, p| m.max(p[0].abs()).max(p[1].abs()));
    // `here` is where the run stands, `kept` the point the open rings hold it as.
    let (mut rings, mut open, mut here, mut kept) = (Vec::new(), Vec::<([f64; 2], DrawingSegment)>::new(), begin, begin);
    for g in segments {
        let forward = g.start() == here;
        let there = if forward { g.end() } else { g.start() };
        open.push((kept, if forward { g.with_ends(kept, there) } else { g.with_ends(there, kept) }));
        (here, kept) = (there, there);
        let Some(back) = (0..open.len() - 1).rev().find(|&i| distance2(open[i].0, there) <= 1e-7 * size) else { continue };
        // Closed where it began, to the last digit; the run goes on from there.
        kept = open[back].0;
        let mut ring: Vec<DrawingSegment> = open.drain(back..).map(|(_, g)| g).collect();
        let last = ring.last_mut().expect("a ring has segments");
        *last = if forward { last.with_ends(last.start(), kept) } else { last.with_ends(kept, last.end()) };
        rings.push(Ring { from: kept, segments: ring });
    }
    if open.is_empty() { rings } else { Vec::new() }
}

/// The signed area a ring encloses, walked as its segments follow one another
/// (counter-clockwise positive).
fn ring_area(ring: &Ring) -> f64 {
    let (mut here, mut area) = (ring.from, 0.0);
    for g in &ring.segments {
        let forward = g.start() == here;
        // Between the chord and the segment, run from its start to its end.
        let beyond = match *g {
            DrawingSegment::Line { .. } => 0.0,
            DrawingSegment::Arc { center, radius, a, b } => {
                let sweep = arc_angles(center, a, b).1;
                0.5 * radius * radius * (sweep - sweep.sin())
            }
            DrawingSegment::EllipseArc { center, u, v, a, b } => {
                let sweep = ellipse_arc_span(center, u, v, a, b).1;
                0.5 * (u[0] * v[1] - u[1] * v[0]) * (sweep - sweep.sin())
            }
            DrawingSegment::Cubic { p } => {
                let cross = |a: [f64; 2], b: [f64; 2]| a[0] * b[1] - a[1] * b[0];
                let d = |i: usize| [p[i][0] - p[0][0], p[i][1] - p[0][1]];
                // Green's integral of the cubic about its start.
                0.05 * (3.0 * cross(d(1), d(2)) + 3.0 * cross(d(1), d(3)) + 6.0 * cross(d(2), d(3)))
            }
        };
        let there = if forward { g.end() } else { g.start() };
        area += 0.5 * (here[0] * there[1] - here[1] * there[0]) + if forward { beyond } else { -beyond };
        here = there;
    }
    area
}

/// The point midway along a segment.
fn segment_middle(g: &DrawingSegment) -> [f64; 2] {
    match *g {
        DrawingSegment::Line { a, b } => [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])],
        DrawingSegment::Arc { center, radius, a, b } => {
            let (from, sweep) = arc_angles(center, a, b);
            ellipse_point(center, [radius, 0.0], [0.0, radius], from + 0.5 * sweep)
        }
        DrawingSegment::EllipseArc { center, u, v, a, b } => {
            let (from, sweep) = ellipse_arc_span(center, u, v, a, b);
            ellipse_point(center, u, v, from + 0.5 * sweep)
        }
        DrawingSegment::Cubic { p } => cubic_at(&p, 0.5),
    }
}

/// A closed loop, counter-clockwise, as the travels round it; `None` for a
/// circle or an ellipse.
fn loop_travels(l: &Loop2) -> Result<Option<Vec<Travel>>, String> {
    let mut travels = match &l.curve {
        Curve2::Circle { .. } | Curve2::Ellipse { .. } => return Ok(None),
        Curve2::Polygon(p) => edges(p).filter(|(a, b)| a != b).map(|(a, b)| Travel::Line { a, b }).collect::<Vec<_>>(),
        Curve2::Path(segments) => {
            // Walked from segment 0's end that segment 1 does not share.
            let shares = |p: [f64; 2]| segments.len() > 1 && (segments[1].start() == p || segments[1].end() == p);
            let mut here = if shares(segments[0].end()) { segments[0].start() } else { segments[0].end() };
            let mut travels = Vec::with_capacity(segments.len());
            for g in segments {
                let forward = g.start() == here;
                let there = if forward { g.end() } else { g.start() };
                travels.push(match *g {
                    DrawingSegment::Line { .. } => Travel::Line { a: here, b: there },
                    DrawingSegment::Arc { center, radius, .. } => Travel::Arc { center, radius, a: here, b: there, ccw: forward },
                    DrawingSegment::Cubic { .. } => return Err("offset() of a Bézier curve has no exact outline yet".into()),
                    DrawingSegment::EllipseArc { .. } => return Err("offset() of an elliptical arc has no exact outline yet".into()),
                });
                here = there;
            }
            travels
        }
    };
    if travels_area(&travels) < 0.0 {
        travels = travels.into_iter().rev().map(|t| match t {
            Travel::Line { a, b } => Travel::Line { a: b, b: a },
            Travel::Arc { center, radius, a, b, ccw } => Travel::Arc { center, radius, a: b, b: a, ccw: !ccw },
        }).collect();
    }
    Ok(Some(travels))
}

/// The signed area a closed run of travels encloses (counter-clockwise
/// positive): the chords' polygon and each arc's segment beyond its chord.
fn travels_area(travels: &[Travel]) -> f64 {
    travels
        .iter()
        .map(|t| match *t {
            Travel::Line { a, b } => 0.5 * (a[0] * b[1] - b[0] * a[1]),
            Travel::Arc { center, radius, a, b, ccw } => {
                let (u, w) = ([a[0] - center[0], a[1] - center[1]], [b[0] - center[0], b[1] - center[1]]);
                let mut turn = (u[0] * w[1] - u[1] * w[0]).atan2(dot2(u, w));
                if ccw && turn <= 0.0 {
                    turn += TAU;
                } else if !ccw && turn >= 0.0 {
                    turn -= TAU;
                }
                0.5 * (a[0] * b[1] - b[0] * a[1]) + 0.5 * radius * radius * (turn - turn.sin())
            }
        })
        .sum()
}

/// A loop's outline `grow` outside it (inside when negative), exactly, or
/// `None` when it vanishes: a circle shrunk to nothing, or a convex loop
/// whose inward offset closes up. What else would split or cross is refused.
fn offset_loop(l: &Loop2, grow: f64, join: OffsetJoin, tol: f64) -> Result<Option<DrawingLoop>, String> {
    if let Curve2::Circle { center, radius } = l.curve {
        return Ok((radius + grow > 0.0).then_some(DrawingLoop::Circle { center, radius: radius + grow }));
    }
    if let Curve2::Ellipse { .. } = l.curve {
        return Err("offset() of an ellipse has no exact outline yet".into());
    }
    let travels = loop_travels(l)?.expect("a polygon or a path");
    if let Some(ring) = offset_closed(&travels, grow, join, tol)? {
        return Ok(Some(DrawingLoop::Path(ring)));
    }
    let turns_left = |t: &Travel, u: &Travel| {
        let (p, q) = (tangent_at(u, false), tangent_at(t, true));
        q[0] * p[1] - q[1] * p[0] >= -1e-12
    };
    let convex = travels.iter().all(|t| !matches!(t, Travel::Arc { ccw: false, .. }))
        && (0..travels.len()).all(|i| turns_left(&travels[i], &travels[(i + 1) % travels.len()]));
    if grow < 0.0 && convex {
        return Ok(None);
    }
    Err("offset() splits an outline or runs it over itself, which is not built yet".into())
}

/// The direction of travel at a travel's start or end.
fn tangent_at(t: &Travel, at_end: bool) -> [f64; 2] {
    match *t {
        Travel::Line { a, b } => [b[0] - a[0], b[1] - a[1]],
        Travel::Arc { center, a, b, ccw, .. } => {
            let p = if at_end { b } else { a };
            let u = [p[0] - center[0], p[1] - center[1]];
            if ccw { [-u[1], u[0]] } else { [u[1], -u[0]] }
        }
    }
}

/// How two loops lie: apart, one strictly inside the other, or meeting. An
/// ellipse is only ever found apart, by its bounding box.
fn relation(a: &Loop2, b: &Loop2) -> Relation {
    let (alo, ahi) = a.bbox();
    let (blo, bhi) = b.bbox();
    let eps = 1e-9 * a.size().max(b.size());
    if alo[0] > bhi[0] + eps || blo[0] > ahi[0] + eps || alo[1] > bhi[1] + eps || blo[1] > ahi[1] + eps {
        return Relation::Disjoint;
    }
    if matches!(a.curve, Curve2::Ellipse { .. }) || matches!(b.curve, Curve2::Ellipse { .. }) {
        return Relation::Meets;
    }
    if boundaries_meet(a, b, eps) {
        return Relation::Meets;
    }
    if b.contains(a.sample()) {
        Relation::Inside
    } else if a.contains(b.sample()) {
        Relation::Contains
    } else {
        Relation::Disjoint
    }
}

fn boundaries_meet(a: &Loop2, b: &Loop2, eps: f64) -> bool {
    if matches!(a.curve, Curve2::Path(_)) || matches!(b.curve, Curve2::Path(_)) {
        let (Some(p), Some(q)) = (pieces(&a.curve), pieces(&b.curve)) else { return true };
        return p.iter().any(|g| q.iter().any(|h| pieces_meet(g, h, eps)));
    }
    match (&a.curve, &b.curve) {
        (Curve2::Polygon(p), Curve2::Polygon(q)) => {
            edges(p).any(|(a0, a1)| edges(q).any(|(b0, b1)| segments_meet(a0, a1, b0, b1, eps)))
        }
        (Curve2::Polygon(p), Curve2::Circle { center, radius }) | (Curve2::Circle { center, radius }, Curve2::Polygon(p)) => {
            edges(p).any(|(s0, s1)| {
                let near = segment_distance(*center, s0, s1);
                let far = distance2(*center, s0).max(distance2(*center, s1));
                near <= radius + eps && far >= radius - eps
            })
        }
        (Curve2::Circle { center: c1, radius: r1 }, Curve2::Circle { center: c2, radius: r2 }) => {
            let d = distance2(*c1, *c2);
            d <= r1 + r2 + eps && d >= (r1 - r2).abs() - eps
        }
        _ => true,
    }
}

/// A loop's boundary as lines and arcs (a circle as one whole arc), or
/// `None` for an ellipse.
fn pieces(curve: &Curve2) -> Option<Vec<DrawingSegment>> {
    Some(match curve {
        Curve2::Polygon(p) => edges(p).map(|(a, b)| DrawingSegment::Line { a, b }).collect(),
        Curve2::Circle { center, radius } => {
            let a = [center[0] + radius, center[1]];
            vec![DrawingSegment::Arc { center: *center, radius: *radius, a, b: a }]
        }
        Curve2::Path(segments) => segments.clone(),
        Curve2::Ellipse { .. } => return None,
    })
}

/// Whether a loop's pieces cross or touch other than where they follow one
/// another: pieces not adjacent in the loop must not come within `eps`; a
/// Bézier is first split where it turns, into pieces none of which can meet
/// itself or its neighbour from the same Bézier, and a Bézier must meet its
/// neighbours in the loop only at their joint, as an arc must.
pub(crate) fn path_crosses_itself(segments: &[DrawingSegment], eps: f64) -> bool {
    let mut pieces: Vec<(usize, DrawingSegment)> = Vec::new();
    for (k, g) in segments.iter().enumerate() {
        let mut split = match *g {
            DrawingSegment::Cubic { p } => turn_limited(p, 0).into_iter().map(|c| DrawingSegment::Cubic { p: c }).collect(),
            DrawingSegment::EllipseArc { .. } => ellipse_turn_limited(*g),
            g => vec![g],
        };
        // In the loop's order: from the end the segment before shares.
        let before = &segments[(k + segments.len() - 1) % segments.len()];
        if segments.len() > 1 && g.start() != before.start() && g.start() != before.end() {
            split.reverse();
        }
        pieces.extend(split.into_iter().map(|piece| (k, piece)));
    }
    let n = pieces.len();
    // Pieces told apart from their neighbours by subdivision.
    let cubic = |g: &DrawingSegment| matches!(g, DrawingSegment::Cubic { .. } | DrawingSegment::EllipseArc { .. });
    let mut budget = MEET_BUDGET;
    for i in 0..n {
        for j in i + 1..n {
            let ((si, gi), (sj, gj)) = (pieces[i], pieces[j]);
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            if !adjacent {
                if curves_meet(gi, gj, eps, None, &mut budget) {
                    return true;
                }
            } else if si != sj && (cubic(&gi) || cubic(&gj)) {
                // Neighbours from different segments: they share one end.
                let joint = [gi.start(), gi.end()].into_iter().find(|&q| q == gj.start() || q == gj.end());
                if curves_meet(gi, gj, eps, joint, &mut budget) {
                    return true;
                }
            } else if neighbours_cross(&gi, &gj) {
                return true;
            }
        }
    }
    false
}

/// Pieces within this many tolerances of their joint are told apart by
/// their directions from it alone.
const JOINT_REACH: f64 = 1024.0;

/// How many splits a meeting test may make before it counts the pieces as
/// meeting (it cannot prove them apart).
const MEET_BUDGET: usize = 200_000;

/// Whether two lines, arcs or Béziers come within `eps` of each other. Lines
/// and arcs are measured exactly; a Bézier is split until it lies within
/// `eps / 4` of its chord, then measured as that chord with that margin.
/// With `joint`, a point both end at, they may meet there: pieces at the
/// joint are split until they are too small to tell, and taken to meet only
/// there unless they leave it along one line. What the budget leaves unproven
/// counts as meeting.
fn pieces_meet(g: &DrawingSegment, h: &DrawingSegment, eps: f64) -> bool {
    let mut budget = MEET_BUDGET;
    curves_meet(*g, *h, eps, None, &mut budget)
}

fn curves_meet(g: DrawingSegment, h: DrawingSegment, eps: f64, joint: Option<[f64; 2]>, budget: &mut usize) -> bool {
    let (glo, ghi) = piece_box(&g);
    let (hlo, hhi) = piece_box(&h);
    if glo[0] > hhi[0] + eps || hlo[0] > ghi[0] + eps || glo[1] > hhi[1] + eps || hlo[1] > ghi[1] + eps {
        return false;
    }
    if *budget == 0 {
        return true;
    }
    *budget -= 1;
    // A line's box can hold all of a curve that keeps to one side of it.
    if beside_line(&g, &h, eps) || beside_line(&h, &g, eps) {
        return false;
    }
    let at_joint = |x: &DrawingSegment| joint.is_some_and(|q| x.start() == q || x.end() == q);
    let diameter = |lo: [f64; 2], hi: [f64; 2]| (hi[0] - lo[0]).hypot(hi[1] - lo[1]);
    if let Some(q) = joint {
        // How far a box reaches from the joint.
        let reach = |lo: [f64; 2], hi: [f64; 2]| (lo[0] - q[0]).abs().max((hi[0] - q[0]).abs()).hypot((lo[1] - q[1]).abs().max((hi[1] - q[1]).abs()));
        if reach(glo, ghi) <= JOINT_REACH * eps && reach(hlo, hhi) <= JOINT_REACH * eps {
            // Both right by the joint: they meet elsewhere only by leaving
            // it the same way.
            let away = |x: &DrawingSegment, lo: [f64; 2], hi: [f64; 2]| {
                if at_joint(x) { leaving(x, q) } else { [0.5 * (lo[0] + hi[0]) - q[0], 0.5 * (lo[1] + hi[1]) - q[1]] }
            };
            let (u, v) = (away(&g, glo, ghi), away(&h, hlo, hhi));
            return dot2(u, v) > (1.0 - 1e-12) * (dot2(u, u) * dot2(v, v)).sqrt();
        }
        if at_joint(&g) || at_joint(&h) {
            let (a, b) = if diameter(glo, ghi) >= diameter(hlo, hhi) { (g, h) } else { (h, g) };
            let (a1, a2) = split_piece(a);
            return curves_meet(a1, b, eps, joint, budget) || curves_meet(a2, b, eps, joint, budget);
        }
    }
    // Away from the joint (or with none): Béziers become chords once flat.
    let flat = |x: &DrawingSegment| match *x {
        DrawingSegment::Cubic { p } => Some(segment_distance(p[1], p[0], p[3]).max(segment_distance(p[2], p[0], p[3]))),
        // Under half a turn the arc lies in the triangle of its ends and the
        // meeting point of its end tangents, its rational-quadratic control
        // point; more is split first.
        DrawingSegment::EllipseArc { a, b, .. } => Some(ellipse_arc_control(x).map_or(f64::INFINITY, |c| segment_distance(c, a, b))),
        _ => None,
    };
    match (flat(&g), flat(&h)) {
        (None, None) => exact_pieces_meet(&g, &h, eps),
        (fg, fh) => {
            let (fg, fh) = (fg.unwrap_or(0.0), fh.unwrap_or(0.0));
            if fg <= eps / 4.0 && fh <= eps / 4.0 {
                let chord = |x: DrawingSegment| match x {
                    DrawingSegment::Cubic { p } => DrawingSegment::Line { a: p[0], b: p[3] },
                    DrawingSegment::EllipseArc { a, b, .. } => DrawingSegment::Line { a, b },
                    x => x,
                };
                return exact_pieces_meet(&chord(g), &chord(h), eps + fg + fh);
            }
            let (a, b) = if fg >= fh { (g, h) } else { (h, g) };
            let (a1, a2) = split_piece(a);
            curves_meet(a1, b, eps, joint, budget) || curves_meet(a2, b, eps, joint, budget)
        }
    }
}

/// An elliptical arc's rational-quadratic control point, where its end
/// tangents meet, when it sweeps under half a turn (its ends and that point
/// hold it); `None` for any other piece or a wider arc.
fn ellipse_arc_control(g: &DrawingSegment) -> Option<[f64; 2]> {
    let DrawingSegment::EllipseArc { center, u, v, a, b } = *g else { return None };
    let (t0, sweep) = ellipse_arc_span(center, u, v, a, b);
    if sweep >= 0.9 * std::f64::consts::PI {
        return None;
    }
    let h = 0.5 * sweep;
    let m = ellipse_point([0.0, 0.0], u, v, t0 + h);
    let k = 1.0 / h.cos();
    Some([center[0] + k * m[0], center[1] + k * m[1]])
}

/// Whether `curve` lies wholly more than `eps` to one side of the line
/// through `line` (a line): the points holding it (a Bézier's control
/// points, an elliptical arc's ends and control point, a line's ends) do.
fn beside_line(curve: &DrawingSegment, line: &DrawingSegment, eps: f64) -> bool {
    let DrawingSegment::Line { a, b } = *line else { return false };
    let hull: Vec<[f64; 2]> = match *curve {
        DrawingSegment::Line { a, b } => vec![a, b],
        DrawingSegment::Cubic { p } => p.to_vec(),
        DrawingSegment::EllipseArc { a, b, .. } => match ellipse_arc_control(curve) {
            Some(c) => vec![a, c, b],
            None => return false,
        },
        DrawingSegment::Arc { .. } => return false,
    };
    let d = [b[0] - a[0], b[1] - a[1]];
    let length = d[0].hypot(d[1]);
    if length == 0.0 {
        return false;
    }
    let side = |q: [f64; 2]| (d[0] * (q[1] - a[1]) - d[1] * (q[0] - a[0])) / length;
    hull.iter().all(|&q| side(q) > eps) || hull.iter().all(|&q| side(q) < -eps)
}

/// A box holding the piece: a Bézier's control points hold it.
fn piece_box(g: &DrawingSegment) -> ([f64; 2], [f64; 2]) {
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    let mut take = |q: [f64; 2]| {
        for k in 0..2 {
            lo[k] = lo[k].min(q[k]);
            hi[k] = hi[k].max(q[k]);
        }
    };
    match *g {
        DrawingSegment::Line { a, b } => {
            take(a);
            take(b);
        }
        DrawingSegment::Cubic { p } => p.into_iter().for_each(&mut take),
        DrawingSegment::EllipseArc { center, u, v, a, b } => {
            take(a);
            take(b);
            for t in ellipse_arc_turns(center, u, v, a, b, [0, 1]) {
                take(ellipse_point(center, u, v, t));
            }
        }
        DrawingSegment::Arc { center, radius, a, b } => {
            take(a);
            take(b);
            for (k, axis) in [[1.0, 0.0], [0.0, 1.0], [-1.0, 0.0], [0.0, -1.0]].into_iter().enumerate() {
                if arc_sweeps(center, a, b, k as f64 * FRAC_PI_2) {
                    take([center[0] + radius * axis[0], center[1] + radius * axis[1]]);
                }
            }
        }
    }
    (lo, hi)
}

/// The piece's direction leaving its end `q`.
fn leaving(g: &DrawingSegment, q: [f64; 2]) -> [f64; 2] {
    let toward = |from: [f64; 2], to: [f64; 2]| [to[0] - from[0], to[1] - from[1]];
    match *g {
        DrawingSegment::Line { a, b } => if a == q { toward(a, b) } else { toward(b, a) },
        DrawingSegment::Cubic { p } => {
            let c = if p[0] == q { p } else { [p[3], p[2], p[1], p[0]] };
            // The first control point apart from the end gives the tangent.
            c[1..].iter().map(|&x| toward(c[0], x)).find(|d| dot2(*d, *d) > 0.0).unwrap_or([0.0, 0.0])
        }
        DrawingSegment::Arc { center, a, .. } => {
            let r = toward(center, q);
            // Counter-clockwise from a; clockwise leaving b.
            if a == q { [-r[1], r[0]] } else { [r[1], -r[0]] }
        }
        DrawingSegment::EllipseArc { center, u, v, a, b } => {
            // The derivative -u sin t + v cos t, forward from a, back from b.
            let (t0, sweep) = ellipse_arc_span(center, u, v, a, b);
            let t = if a == q { t0 } else { t0 + sweep };
            let d = ellipse_point([0.0, 0.0], v, [-u[0], -u[1]], t);
            if a == q { d } else { [-d[0], -d[1]] }
        }
    }
}

/// The piece split in two halves.
fn split_piece(g: DrawingSegment) -> (DrawingSegment, DrawingSegment) {
    match g {
        DrawingSegment::Line { a, b } => {
            let m = [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])];
            (DrawingSegment::Line { a, b: m }, DrawingSegment::Line { a: m, b })
        }
        DrawingSegment::Cubic { p } => {
            let (l, r) = split_cubic(p, 0.5);
            (DrawingSegment::Cubic { p: l }, DrawingSegment::Cubic { p: r })
        }
        DrawingSegment::Arc { center, radius, a, b } => {
            let (t0, sweep) = arc_angles(center, a, b);
            let t = t0 + 0.5 * sweep;
            let m = [center[0] + radius * t.cos(), center[1] + radius * t.sin()];
            (DrawingSegment::Arc { center, radius, a, b: m }, DrawingSegment::Arc { center, radius, a: m, b })
        }
        DrawingSegment::EllipseArc { center, u, v, a, b } => {
            let (t0, sweep) = ellipse_arc_span(center, u, v, a, b);
            let m = ellipse_point(center, u, v, t0 + 0.5 * sweep);
            (DrawingSegment::EllipseArc { center, u, v, a, b: m }, DrawingSegment::EllipseArc { center, u, v, a: m, b })
        }
    }
}

/// An elliptical arc split until its direction turns by less than a right
/// angle across each piece, and its parameter by at most a quarter turn
/// (so its control point holds it, however thin the ellipse): such a piece
/// cannot meet itself, nor its neighbour from the same arc.
fn ellipse_turn_limited(g: DrawingSegment) -> Vec<DrawingSegment> {
    let mut out = Vec::new();
    let mut todo = vec![(g, 0usize)];
    while let Some((g, depth)) = todo.pop() {
        let (d0, d1) = (leaving(&g, g.start()), leaving(&g, g.end()));
        // Leaving the end runs backward: the turn is between d0 and -d1.
        let narrow = dot2(d0, [-d1[0], -d1[1]]) > std::f64::consts::FRAC_1_SQRT_2 * (dot2(d0, d0) * dot2(d1, d1)).sqrt();
        let DrawingSegment::EllipseArc { center, u, v, a, b } = g else { unreachable!("an elliptical arc") };
        let short = ellipse_arc_span(center, u, v, a, b).1 <= FRAC_PI_2;
        if (narrow && short) || depth >= 16 {
            out.push(g);
        } else {
            let (l, r) = split_piece(g);
            todo.push((r, depth + 1));
            todo.push((l, depth + 1));
        }
    }
    out
}

/// The point of a cubic Bézier at `t`.
pub(super) fn cubic_at(p: &[[f64; 2]; 4], t: f64) -> [f64; 2] {
    let m = 1.0 - t;
    let (a, b, c, d) = (m * m * m, 3.0 * m * m * t, 3.0 * m * t * t, t * t * t);
    [a * p[0][0] + b * p[1][0] + c * p[2][0] + d * p[3][0], a * p[0][1] + b * p[1][1] + c * p[2][1] + d * p[3][1]]
}

/// De Casteljau: the cubic's pieces before and after `t`.
pub(super) fn split_cubic(p: [[f64; 2]; 4], t: f64) -> ([[f64; 2]; 4], [[f64; 2]; 4]) {
    let lerp = |a: [f64; 2], b: [f64; 2]| [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])];
    let (q0, q1, q2) = (lerp(p[0], p[1]), lerp(p[1], p[2]), lerp(p[2], p[3]));
    let (r0, r1) = (lerp(q0, q1), lerp(q1, q2));
    let m = lerp(r0, r1);
    ([p[0], q0, r0, m], [m, r1, q2, p[3]])
}

/// The parameters in (0, 1) where a cubic's coordinate `k` turns (its
/// derivative is zero), in order.
fn cubic_turns(p: [[f64; 2]; 4], k: usize) -> Vec<f64> {
    // The derivative is 3 (a t^2 + b t + c) with these coefficients.
    let (d0, d1, d2) = (p[1][k] - p[0][k], p[2][k] - p[1][k], p[3][k] - p[2][k]);
    let (a, b, c) = (d0 - 2.0 * d1 + d2, 2.0 * (d1 - d0), d0);
    let mut roots = Vec::new();
    let scale = d0.abs().max(d1.abs()).max(d2.abs());
    if a.abs() <= 1e-12 * scale {
        if b != 0.0 {
            roots.push(-c / b);
        }
    } else {
        let disc = b * b - 4.0 * a * c;
        if disc >= 0.0 {
            let q = -0.5 * (b + b.signum() * disc.sqrt());
            roots.push(q / a);
            if q != 0.0 {
                roots.push(c / q);
            }
        }
    }
    roots.retain(|t| *t > 0.0 && *t < 1.0);
    roots.sort_by(f64::total_cmp);
    roots
}

/// A cubic split until each piece's direction turns by less than a right
/// angle across it (its derivative's control points lie within 45 degrees of
/// one another): such a piece cannot meet itself, nor its neighbour.
fn turn_limited(p: [[f64; 2]; 4], depth: usize) -> Vec<[[f64; 2]; 4]> {
    let d: Vec<[f64; 2]> = (0..3).map(|i| [p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]]).filter(|v| dot2(*v, *v) > 0.0).collect();
    let narrow = d.iter().all(|u| d.iter().all(|v| dot2(*u, *v) >= std::f64::consts::FRAC_1_SQRT_2 * (dot2(*u, *u) * dot2(*v, *v)).sqrt()));
    if narrow || depth >= 16 {
        return vec![p];
    }
    let (l, r) = split_cubic(p, 0.5);
    let mut out = turn_limited(l, depth + 1);
    out.extend(turn_limited(r, depth + 1));
    out
}

/// Whether two lines or arcs come within `eps` of each other: the least
/// distance between them is at an end of one, where they cross, or along
/// the line through the centres (or the perpendicular from a centre to a
/// line), and each of those is measured exactly.
fn exact_pieces_meet(g: &DrawingSegment, h: &DrawingSegment, eps: f64) -> bool {
    match (*g, *h) {
        (DrawingSegment::Line { a, b }, DrawingSegment::Line { a: c, b: d }) => segments_meet(a, b, c, d, eps),
        (DrawingSegment::Line { a: s0, b: s1 }, arc @ DrawingSegment::Arc { .. })
        | (arc @ DrawingSegment::Arc { .. }, DrawingSegment::Line { a: s0, b: s1 }) => {
            let DrawingSegment::Arc { center, radius, a, b } = arc else { unreachable!() };
            if segment_distance(a, s0, s1) <= eps || segment_distance(b, s0, s1) <= eps {
                return true;
            }
            if point_arc_distance(s0, &arc) <= eps || point_arc_distance(s1, &arc) <= eps {
                return true;
            }
            // Where the line through the segment crosses the circle, and the
            // circle's points nearest and farthest along the perpendicular.
            let dir = [s1[0] - s0[0], s1[1] - s0[1]];
            let len2 = dot2(dir, dir);
            let t_foot = dot2([center[0] - s0[0], center[1] - s0[1]], dir) / len2;
            let foot = [s0[0] + t_foot * dir[0], s0[1] + t_foot * dir[1]];
            let off = distance2(foot, center);
            let mut candidates: Vec<(f64, [f64; 2])> = Vec::new();
            if off <= radius {
                let half = ((radius * radius - off * off).max(0.0) / len2).sqrt();
                for t in [t_foot - half, t_foot + half] {
                    candidates.push((t, [s0[0] + t * dir[0], s0[1] + t * dir[1]]));
                }
            }
            if off > 0.0 {
                let n = [(foot[0] - center[0]) / off, (foot[1] - center[1]) / off];
                for side in [1.0, -1.0] {
                    candidates.push((t_foot, [center[0] + side * radius * n[0], center[1] + side * radius * n[1]]));
                }
            }
            candidates.into_iter().any(|(t, q)| {
                (0.0..=1.0).contains(&t)
                    && arc_sweeps(center, a, b, (q[1] - center[1]).atan2(q[0] - center[0]))
                    && segment_distance(q, s0, s1) <= eps
            })
        }
        (one @ DrawingSegment::Arc { center: c1, radius: r1, a: a1, b: b1 }, other @ DrawingSegment::Arc { center: c2, radius: r2, a: a2, b: b2 }) => {
            if [a1, b1].iter().any(|&p| point_arc_distance(p, &other) <= eps) || [a2, b2].iter().any(|&p| point_arc_distance(p, &one) <= eps) {
                return true;
            }
            let d = distance2(c1, c2);
            if d == 0.0 {
                // Concentric: apart by |r1 - r2| wherever both sweep, which
                // an end of one then shows.
                return false;
            }
            let u = [(c2[0] - c1[0]) / d, (c2[1] - c1[1]) / d];
            let mut points = Vec::new();
            // Where the circles cross.
            let x = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
            if r1 * r1 - x * x >= 0.0 {
                let y = (r1 * r1 - x * x).sqrt();
                for side in [1.0, -1.0] {
                    points.push([c1[0] + x * u[0] - side * y * u[1], c1[1] + x * u[1] + side * y * u[0]]);
                }
            }
            // The first circle's points on the line through the centres.
            for side in [1.0, -1.0] {
                points.push([c1[0] + side * r1 * u[0], c1[1] + side * r1 * u[1]]);
            }
            let on_one = |q: [f64; 2]| arc_sweeps(c1, a1, b1, (q[1] - c1[1]).atan2(q[0] - c1[0]));
            if points.iter().any(|&q| on_one(q) && point_arc_distance(q, &other) <= eps) {
                return true;
            }
            // The second circle's points on that line, against the first.
            [1.0, -1.0].iter().any(|side| {
                let q = [c2[0] + side * r2 * u[0], c2[1] + side * r2 * u[1]];
                arc_sweeps(c2, a2, b2, (q[1] - c2[1]).atan2(q[0] - c2[0])) && point_arc_distance(q, &one) <= eps
            })
        }
        _ => unreachable!("a Bézier or an elliptical arc is measured as its chords"),
    }
}

/// The distance from `p` to an arc: to the circle where the arc sweeps
/// past p's direction, else to the nearer end.
fn point_arc_distance(p: [f64; 2], arc: &DrawingSegment) -> f64 {
    let DrawingSegment::Arc { center, radius, a, b } = *arc else { unreachable!("an arc") };
    let d = distance2(p, center);
    if d > 0.0 && arc_sweeps(center, a, b, (p[1] - center[1]).atan2(p[0] - center[0])) {
        (d - radius).abs()
    } else if d == 0.0 {
        radius
    } else {
        distance2(p, a).min(distance2(p, b))
    }
}

fn edges(p: &[[f64; 2]]) -> impl Iterator<Item = ([f64; 2], [f64; 2])> + '_ {
    (0..p.len()).map(move |k| (p[k], p[(k + 1) % p.len()]))
}

fn distance2(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let ab = [b[0] - a[0], b[1] - a[1]];
    let len = dot2(ab, ab);
    let t = if len == 0.0 { 0.0 } else { (dot2([p[0] - a[0], p[1] - a[1]], ab) / len).clamp(0.0, 1.0) };
    distance2(p, [a[0] + t * ab[0], a[1] + t * ab[1]])
}

/// Whether two segments cross or come within `eps` of each other.
fn segments_meet(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2], eps: f64) -> bool {
    let cross = |o: [f64; 2], p: [f64; 2], q: [f64; 2]| (p[0] - o[0]) * (q[1] - o[1]) - (p[1] - o[1]) * (q[0] - o[0]);
    let (d1, d2) = (cross(b0, b1, a0), cross(b0, b1, a1));
    let (d3, d4) = (cross(a0, a1, b0), cross(a0, a1, b1));
    if ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) {
        return true;
    }
    segment_distance(a0, b0, b1) <= eps
        || segment_distance(a1, b0, b1) <= eps
        || segment_distance(b0, a0, a1) <= eps
        || segment_distance(b1, a0, a1) <= eps
}

/// A closed polyline's even-odd fill as closed polylines that do not cross
/// themselves: split where two of its sides meet into the run from there
/// round to the meeting and the run on round back, each closed at the
/// meeting point. A point's crossings of the two runs add up to its
/// crossings of the whole, so the parts' even-odd fills, added mod 2, are the
/// whole's. `None` when two sides run along one another.
fn uncrossed(ring: &[[f64; 2]]) -> Option<Vec<Vec<[f64; 2]>>> {
    let n = ring.len();
    let size = ring.iter().flat_map(|p| p.iter()).fold(1.0f64, |m, v| m.max(v.abs()));
    let eps = 1e-12 * size;
    for i in 0..n {
        for j in i + 1..n {
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            let (a, b, c, d) = (ring[i], ring[(i + 1) % n], ring[j], ring[(j + 1) % n]);
            if adjacent || !segments_meet(a, b, c, d, eps) {
                continue;
            }
            let (u, v) = ([b[0] - a[0], b[1] - a[1]], [d[0] - c[0], d[1] - c[1]]);
            let turn = u[0] * v[1] - u[1] * v[0];
            let mut x = if turn.abs() <= eps * (u[0].hypot(u[1]) * v[0].hypot(v[1])).sqrt() {
                // Sides along one line meet at an end of each, or run along
                // one another.
                let touch = [a, b].into_iter().find(|p| [c, d].iter().any(|q| (p[0] - q[0]).hypot(p[1] - q[1]) <= eps))?;
                let along = |p: [f64; 2], o: [f64; 2], w: [f64; 2]| (p[0] - o[0]) * w[0] + (p[1] - o[1]) * w[1];
                let other = if (touch[0] - a[0]).hypot(touch[1] - a[1]) <= eps { b } else { a };
                let far = if [c, d].iter().position(|q| (touch[0] - q[0]).hypot(touch[1] - q[1]) <= eps) == Some(0) { d } else { c };
                let w = [other[0] - touch[0], other[1] - touch[1]];
                if along(far, touch, w) > 0.0 {
                    return None;
                }
                touch
            } else {
                let t = ((c[0] - a[0]) * v[1] - (c[1] - a[1]) * v[0]) / turn;
                [a[0] + t * u[0], a[1] + t * u[1]]
            };
            // A side meeting another at a corner (within the resolution)
            // meets it there.
            if let Some(&corner) = [a, b, c, d].iter().find(|p| (p[0] - x[0]).hypot(p[1] - x[1]) <= 1e-7 * size) {
                x = corner;
            }
            let mut out = Vec::new();
            for run in [ring[i + 1..=j].to_vec(), ring[j + 1..].iter().chain(&ring[..=i]).copied().collect()] {
                let mut part = vec![x];
                for p in run {
                    if part.last() != Some(&p) {
                        part.push(p);
                    }
                }
                while part.len() > 1 && part.first() == part.last() {
                    part.pop();
                }
                if part.len() >= 3 && area2(&part) != 0.0 {
                    out.extend(uncrossed(&part)?);
                }
            }
            return Some(out);
        }
    }
    Some(vec![ring.to_vec()])
}

fn self_intersects(ring: &[[f64; 2]]) -> bool {
    let n = ring.len();
    let size = ring.iter().flat_map(|p| p.iter()).fold(1.0f64, |m, v| m.max(v.abs()));
    let eps = 1e-12 * size;
    for i in 0..n {
        for j in i + 1..n {
            let adjacent = j == i + 1 || (i == 0 && j == n - 1);
            if adjacent {
                continue;
            }
            if segments_meet(ring[i], ring[(i + 1) % n], ring[j], ring[(j + 1) % n], eps) {
                return true;
            }
        }
    }
    false
}

// ===========================================================================
// Sketch JSON
// ===========================================================================

#[derive(Default)]
struct SketchWriter {
    points: Vec<Value>,
    geometries: Vec<Value>,
    next: i64,
}

impl SketchWriter {
    fn id(&mut self) -> i64 {
        self.next += 1;
        self.next
    }

    fn point(&mut self, x: Value, y: Value) -> i64 {
        let id = self.id();
        self.points.push(json!({ "id": id, "x": x, "y": y, "fixed": true }));
        id
    }

    fn geometry(&mut self, kind: &str, points: Vec<i64>, construction: bool) -> i64 {
        let id = self.id();
        self.geometries.push(json!({ "id": id, "type": kind, "points": points, "construction": construction }));
        id
    }

    /// Adds one loop; `symbolic` keeps the leaf's expressions.
    fn add(&mut self, mapper: &mut Mapper, l: &Loop2, symbolic: bool) {
        match (&l.curve, l.symbolic.as_ref().filter(|_| symbolic)) {
            (Curve2::Polygon(_), Some(Symbolic::Square { w, h, center })) => {
                let (x0, x1, y0, y1) = if *center {
                    (w.affine(-0.5, 0.0), w.affine(0.5, 0.0), h.affine(-0.5, 0.0), h.affine(0.5, 0.0))
                } else {
                    (Term::number(0.0), w.clone(), Term::number(0.0), h.clone())
                };
                let corners = [(&x0, &y0), (&x1, &y0), (&x1, &y1), (&x0, &y1)];
                let ids: Vec<i64> = corners.iter().map(|(x, y)| self.point(x.json(), y.json())).collect();
                for k in 0..4 {
                    self.geometry("line", vec![ids[k], ids[(k + 1) % 4]], false);
                }
            }
            (Curve2::Polygon(ring), _) => {
                self.mark(mapper, l);
                let ids: Vec<i64> = ring.iter().map(|p| self.point(json!(p[0]), json!(p[1]))).collect();
                for k in 0..ids.len() {
                    self.geometry("line", vec![ids[k], ids[(k + 1) % ids.len()]], false);
                }
            }
            (Curve2::Circle { center, radius }, Some(Symbolic::Circle { r, x })) => {
                let cx = x.clone().unwrap_or(Term::number(center[0]));
                let c = self.point(cx.json(), json!(center[1]));
                let edge = match (&cx.text, &r.text) {
                    (None, None) => Term::number(center[0] + radius),
                    (Some(a), Some(b)) => Term { value: center[0] + radius, text: Some(format!("{a} + {b}")) },
                    (Some(a), None) => Term { value: center[0] + radius, text: Some(format!("{a} + {}", number_text(*radius))) },
                    (None, Some(b)) => Term { value: center[0] + radius, text: Some(format!("{} + {b}", number_text(center[0]))) },
                };
                let e = self.point(edge.json(), json!(center[1]));
                self.geometry("circle", vec![c, e], false);
            }
            (Curve2::Circle { center, radius }, None) => {
                self.mark(mapper, l);
                let c = self.point(json!(center[0]), json!(center[1]));
                let e = self.point(json!(center[0] + radius), json!(center[1]));
                self.geometry("circle", vec![c, e], false);
            }
            (Curve2::Ellipse { center, u, v }, _) => {
                self.mark(mapper, l);
                let (u, v) = sketch_axes(*u, *v);
                let c = self.point(json!(center[0]), json!(center[1]));
                let a = self.point(json!(center[0] + u[0]), json!(center[1] + u[1]));
                let b = self.point(json!(center[0] + v[0]), json!(center[1] + v[1]));
                self.geometry("ellipse", vec![c, a, b], false);
            }
            (Curve2::Path(segments), _) => {
                self.mark(mapper, l);
                // One point per joint: joined segments share theirs exactly.
                let mut joints: Vec<([f64; 2], i64)> = Vec::new();
                let mut point = |w: &mut Self, p: [f64; 2]| match joints.iter().find(|(q, _)| *q == p) {
                    Some(&(_, id)) => id,
                    None => {
                        let id = w.point(json!(p[0]), json!(p[1]));
                        joints.push((p, id));
                        id
                    }
                };
                for g in segments {
                    match *g {
                        DrawingSegment::Line { a, b } => {
                            let ids = vec![point(self, a), point(self, b)];
                            self.geometry("line", ids, false);
                        }
                        DrawingSegment::Arc { center, a, b, .. } => {
                            let c = self.point(json!(center[0]), json!(center[1]));
                            let ids = vec![c, point(self, a), point(self, b)];
                            self.geometry("arc", ids, false);
                        }
                        DrawingSegment::Cubic { p } => {
                            let (a, b) = (point(self, p[0]), point(self, p[3]));
                            let (c1, c2) = (self.point(json!(p[1][0]), json!(p[1][1])), self.point(json!(p[2][0]), json!(p[2][1])));
                            self.geometry("bezier", vec![a, c1, c2, b], false);
                        }
                        DrawingSegment::EllipseArc { center, u, v, a, b } => {
                            // The sketch's arc runs counter-clockwise.
                            let (a, b) = if u[0] * v[1] - u[1] * v[0] > 0.0 { (a, b) } else { (b, a) };
                            let (u, v) = sketch_axes(u, v);
                            let c = self.point(json!(center[0]), json!(center[1]));
                            let major = self.point(json!(center[0] + u[0]), json!(center[1] + u[1]));
                            let minor = self.point(json!(center[0] + v[0]), json!(center[1] + v[1]));
                            let ids = vec![c, major, minor, point(self, a), point(self, b)];
                            self.geometry("ellipseArc", ids, false);
                        }
                    }
                }
            }
            (Curve2::Circle { .. }, Some(Symbolic::Square { .. })) => unreachable!("a circle is never symbolic as a square"),
        }
    }

    /// A loop written as numbers: its expressions are baked.
    fn mark(&mut self, mapper: &mut Mapper, l: &Loop2) {
        match &l.symbolic {
            Some(Symbolic::Square { w, h, .. }) => {
                mapper.mark_text_unexpressible(w, "a 2D shape sharing its sketch");
                mapper.mark_text_unexpressible(h, "a 2D shape sharing its sketch");
            }
            Some(Symbolic::Circle { r, x }) => {
                mapper.mark_text_unexpressible(r, "a 2D shape sharing its sketch");
                if let Some(x) = x {
                    mapper.mark_text_unexpressible(x, "a 2D shape sharing its sketch");
                }
            }
            None => {}
        }
    }

    /// The revolve axis: a construction line along the sketch's y.
    fn axis(&mut self) -> i64 {
        let a = self.point(json!(0.0), json!(0.0));
        let b = self.point(json!(0.0), json!(1.0));
        self.geometry("line", vec![a, b], true)
    }

    fn json(&self) -> Value {
        json!({ "points": self.points, "geometries": self.geometries, "constraints": [] })
    }
}

// ===========================================================================
// SHA-256 (FIPS 180-4), for the import record
// ===========================================================================

/// An ellipse's axes as the sketch reads them, the first axis's end and
/// the second's across it: conjugate semi-axes that are not at right
/// angles become the principal ones.
fn sketch_axes(u: [f64; 2], v: [f64; 2]) -> ([f64; 2], [f64; 2]) {
    if dot2(u, v).abs() <= 1e-12 * dot2(u, u).max(dot2(v, v)) {
        (u, v)
    } else {
        principal_axes(u, v)
    }
}

fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98,
        0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8,
        0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
        0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] =
        [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    let mut message = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    message.push(0x80);
    while message.len() % 64 != 56 {
        message.push(0);
    }
    message.extend_from_slice(&bits.to_be_bytes());
    for block in message.chunks(64) {
        let mut w = [0u32; 64];
        for t in 0..16 {
            w[t] = u32::from_be_bytes([block[4 * t], block[4 * t + 1], block[4 * t + 2], block[4 * t + 3]]);
        }
        for t in 16..64 {
            let s0 = w[t - 15].rotate_right(7) ^ w[t - 15].rotate_right(18) ^ (w[t - 15] >> 3);
            let s1 = w[t - 2].rotate_right(17) ^ w[t - 2].rotate_right(19) ^ (w[t - 2] >> 10);
            w[t] = w[t - 16].wrapping_add(s0).wrapping_add(w[t - 7]).wrapping_add(s1);
        }
        let mut v = h;
        for t in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(K[t]).wrapping_add(w[t]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [t1.wrapping_add(t2), v[0], v[1], v[2], v[3].wrapping_add(t1), v[4], v[5], v[6]];
        }
        for k in 0..8 {
            h[k] = h[k].wrapping_add(v[k]);
        }
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}


/// An OFF mesh (`OFF`, the counts, the corners, then each face as its corner
/// count and indices; `#` starts a comment): xyz triples and triangle
/// indices. A face of more than three corners is fanned from its first
/// corner, and refused when a fan triangle turns against the face (a face the
/// fan would cut wrongly).
fn read_off(text: &str) -> Result<(Vec<f64>, Vec<u32>), String> {
    let mut lines = text.lines().map(|l| l.split('#').next().unwrap_or("").trim()).filter(|l| !l.is_empty());
    let header = lines.next().ok_or("empty file")?;
    let rest = header.strip_prefix("OFF").ok_or(format!("'{header}' is not an OFF header"))?;
    let counts_line = if rest.trim().is_empty() { lines.next().ok_or("missing counts")? } else { rest };
    let counts: Vec<usize> = counts_line.split_whitespace().map(|w| w.parse::<usize>()).collect::<Result<_, _>>().map_err(|_| format!("unreadable counts '{counts_line}'"))?;
    let [nv, nf, ..] = counts[..] else { return Err(format!("unreadable counts '{counts_line}'")) };
    let mut positions = Vec::with_capacity(nv * 3);
    for _ in 0..nv {
        let line = lines.next().ok_or("fewer corners than the count")?;
        let xyz: Vec<f64> = line.split_whitespace().take(3).map(|w| w.parse::<f64>()).collect::<Result<_, _>>().map_err(|_| format!("unreadable corner '{line}'"))?;
        if xyz.len() < 3 || xyz.iter().any(|v| !v.is_finite()) {
            return Err(format!("unreadable corner '{line}'"));
        }
        positions.extend(xyz);
    }
    let corner = |i: usize| [positions[i * 3], positions[i * 3 + 1], positions[i * 3 + 2]];
    let mut indices = Vec::new();
    for _ in 0..nf {
        let line = lines.next().ok_or("fewer faces than the count")?;
        let mut w = line.split_whitespace().map(|w| w.parse::<usize>());
        let n = w.next().and_then(Result::ok).ok_or(format!("unreadable face '{line}'"))?;
        let face: Vec<usize> = w.take(n).collect::<Result<_, _>>().map_err(|_| format!("unreadable face '{line}'"))?;
        if face.len() != n || n < 3 || face.iter().any(|&i| i >= nv) {
            return Err(format!("unreadable face '{line}'"));
        }
        let p: Vec<[f64; 3]> = face.iter().map(|&i| corner(i)).collect();
        let mut normal = [0.0; 3];
        for k in 0..n {
            let (a, b) = (p[k], p[(k + 1) % n]);
            normal[0] += (a[1] - b[1]) * (a[2] + b[2]);
            normal[1] += (a[2] - b[2]) * (a[0] + b[0]);
            normal[2] += (a[0] - b[0]) * (a[1] + b[1]);
        }
        for k in 1..n - 1 {
            let (u, v) = (sub3(p[k], p[0]), sub3(p[k + 1], p[0]));
            let c = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            if n > 3 && c[0] * normal[0] + c[1] * normal[1] + c[2] * normal[2] < 0.0 {
                return Err(format!("face '{line}' is not convex, and is not cut into triangles"));
            }
            indices.extend([face[0] as u32, face[k] as u32, face[k + 1] as u32]);
        }
    }
    Ok((positions, indices))
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
