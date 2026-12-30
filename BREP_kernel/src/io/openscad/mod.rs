//! OpenSCAD programs: our own lexer, parser and evaluator, written from the
//! public language manual, producing the program's CSG tree with exact
//! parameters. Nothing here builds geometry and nothing facets: `$fn`, `$fa`
//! and `$fs` are values a program may read and are recorded on curved leaves,
//! never applied. The feature pipeline turns the tree into a feature history.
//!
//! Files reach the evaluator only through an [`OpenScadResolver`], so the same
//! code runs natively and in the browser build.

mod ast;
mod csg;
mod drawing;
mod dxf;
mod eval;
mod functions;
mod lex;
mod modules;
mod object;
mod parse;
mod print;
mod random;
mod svg;
mod offset_curve;
mod surface;
mod svg_xml;
mod text;
mod value;

pub use csg::{CsgKind, CsgNode, MeshFormat, ModuleCall, Num, OffsetCorners, Provenance, Resolution, TransformOp};
pub use drawing::{DrawingLoop, DrawingSegment};
pub(crate) use drawing::{ellipse_arc_span, ellipse_point, principal_axes};
pub(crate) use offset_curve::{neighbours_cross, offset_closed, swept_side, Join as OffsetJoin, Travel};
pub use dxf::{read_dxf, DrawingPlacement};
pub use surface::{read_surface, Heights, SurfaceUnread, MAX_SURFACE_POINTS};
pub use svg::{read_svg, SvgPlacement};
pub use text::{font_names, same_style};

/// Supplies the text of `include` and `use` files.
pub trait OpenScadResolver {
    /// The file `path` names, as written in a statement of the file `from`:
    /// its origin (a stable name for messages and provenance) and its text.
    fn load(&self, from: &str, path: &str) -> Result<(String, String), String>;
    /// The data file `import(path)` names in the file `from` (a mesh, read
    /// as bytes): its origin and its content. A resolver without data files
    /// refuses by name, and the import makes nothing with a warning.
    fn load_data(&self, _from: &str, path: &str) -> Result<(String, Vec<u8>), String> {
        Err(format!("no data file source for '{path}'"))
    }
    /// A font where the import runs, by family and style as OpenSCAD names
    /// them (`"Liberation Sans"`, `"Regular"`): its origin and bytes; `None`
    /// when it is not there (a resolver with no fonts has none).
    fn font(&self, _family: &str, _style: &str) -> Option<(String, Vec<u8>)> {
        None
    }
    /// The font `text()` uses in place of a missing one: the host's own font
    /// in that style (or its regular one), its origin and bytes. `None` when
    /// the host has none, and `text()` is then refused by name.
    fn fallback_font(&self, _style: &str) -> Option<(String, Vec<u8>)> {
        None
    }
}

/// A resolver for a program that includes nothing: every load fails by name.
pub struct NoFiles;

impl OpenScadResolver for NoFiles {
    fn load(&self, _from: &str, path: &str) -> Result<(String, String), String> {
        Err(format!("no file source for '{path}'"))
    }
}

/// Budgets that stop a runaway program by name instead of exhausting memory
/// or the stack.
#[derive(Clone, Copy, Debug)]
pub struct OpenScadLimits {
    /// Stack the evaluator may use for nested calls and expressions (tail
    /// calls do not nest). The default fits a 2 MiB thread with room to spare;
    /// a caller on a bigger stack may raise it.
    pub stack_bytes: usize,
    /// Iterations of all loops together.
    pub iterations: u64,
    /// Elements of one vector.
    pub list_length: usize,
    /// Nesting depth: of vectors inside one another, and of the program text
    /// (blocks, children and expressions).
    pub nesting: u32,
    /// CSG nodes in the tree.
    pub nodes: usize,
    /// Nested `include` files.
    pub include_depth: usize,
}

impl Default for OpenScadLimits {
    fn default() -> Self {
        OpenScadLimits { stack_bytes: 1 << 20, iterations: 50_000_000, list_length: 10_000_000, nesting: 1000, nodes: 2_000_000, include_depth: 64 }
    }
}

#[derive(Clone, Debug, Default)]
pub struct OpenScadOptions {
    /// `name = expression` overrides, applied after the program's own
    /// top-level assignments (the last assignment of a name wins).
    pub defines: Vec<(String, String)>,
    pub limits: OpenScadLimits,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OpenScadMessageKind {
    Echo,
    Warning,
    Error,
}

#[derive(Clone, Debug, PartialEq)]
pub struct OpenScadMessage {
    pub kind: OpenScadMessageKind,
    /// For an echo, exactly the text after `ECHO: `.
    pub text: String,
    /// Index into [`OpenScadEvaluation::files`].
    pub file: u32,
    pub line: u32,
}

#[derive(Clone, Debug, PartialEq)]
pub enum OpenScadErrorKind {
    Syntax,
    Evaluation,
    Assert,
    /// A budget of [`OpenScadLimits`], by name.
    Limit { name: String },
}

#[derive(Clone, Debug, PartialEq)]
pub struct OpenScadError {
    pub kind: OpenScadErrorKind,
    pub file: u32,
    pub line: u32,
    pub message: String,
}

impl std::fmt::Display for OpenScadError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "line {}: {}", self.line, self.message)
    }
}

/// A top-level variable of the main file.
#[derive(Clone, Debug, PartialEq)]
pub struct TopVariable {
    pub name: String,
    /// Its value when that is a number.
    pub value: Option<f64>,
    /// Its defining expression as program text.
    pub expression: String,
    /// Whether any use of it was computed on (arithmetic, a loop, a
    /// condition, a call) rather than a plain parameter reference.
    pub computed_use: bool,
}

#[derive(Debug)]
pub struct OpenScadEvaluation {
    /// The program's tree (an implicit union at the root), or the error that
    /// stopped evaluation.
    pub root: Result<CsgNode, OpenScadError>,
    /// Echo, warning and error lines in the order they happened.
    pub messages: Vec<OpenScadMessage>,
    /// Origins of the main file (index 0) and every included or used file.
    pub files: Vec<String>,
    /// Top-level variables of the main file, in program order.
    pub variables: Vec<TopVariable>,
    /// Calls whose value OpenSCAD would read and the importer does not
    /// (`textmetrics` of a text it cannot lay out, `dxf_dim` or `dxf_cross` of a
    /// drawing it cannot read): each undef here, so a solid built after one may not be OpenSCAD's.
    pub unread: Vec<OpenScadMessage>,
}

/// Evaluates an OpenSCAD program to its CSG tree.
pub fn evaluate_openscad(
    source: &str,
    origin: &str,
    resolver: &dyn OpenScadResolver,
    options: &OpenScadOptions,
) -> OpenScadEvaluation {
    eval::evaluate(source, origin, resolver, options)
}

/// Messages collected during evaluation.
/// The address of a local of the caller's frame: stack use is the distance
/// between two of these.
#[inline(never)]
pub(crate) fn stack_address() -> usize {
    let marker = 0u8;
    std::hint::black_box(&marker) as *const u8 as usize
}

/// Stack the evaluation may use, measured from `base`.
#[derive(Clone, Copy)]
pub(crate) struct StackBudget {
    pub base: usize,
    pub bytes: usize,
}

impl StackBudget {
    pub fn exceeded(&self) -> bool {
        self.base.abs_diff(stack_address()) > self.bytes
    }
}

pub(crate) struct Diagnostics {
    pub messages: Vec<OpenScadMessage>,
}

impl Diagnostics {
    pub fn warn(&mut self, file: u32, line: u32, text: impl Into<String>) {
        self.messages.push(OpenScadMessage { kind: OpenScadMessageKind::Warning, text: text.into(), file, line });
    }

    pub fn echo(&mut self, file: u32, line: u32, text: String) {
        self.messages.push(OpenScadMessage { kind: OpenScadMessageKind::Echo, text, file, line });
    }
}

