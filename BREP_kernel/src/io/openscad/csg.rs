//! The evaluated CSG tree: what an OpenSCAD program describes, with exact
//! parameters, before anything is built. Every node says which call made it
//! and inside which user modules, and every number that came straight from a
//! top-level variable names that variable, so a feature history can be
//! written from the tree with the program's own names and parameters.

use std::rc::Rc;

/// A number and, when it was a plain reference to a top-level variable
/// (possibly passed through module parameters unchanged), that variable.
#[derive(Clone, Debug, PartialEq)]
pub struct Num {
    pub value: f64,
    pub reference: Option<String>,
}

impl Num {
    pub fn plain(value: f64) -> Num {
        Num { value, reference: None }
    }
}

/// `$fn`, `$fa`, `$fs` in effect at a curved leaf. They never facet anything
/// here; they are kept so a checker can bound the reference program's
/// faceting error at this leaf.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Resolution {
    pub fn_: f64,
    pub fa: f64,
    pub fs: f64,
}

/// One user-module instantiation on the path to a node.
#[derive(Clone, Debug, PartialEq)]
pub struct ModuleCall {
    pub name: String,
    /// Index into [`super::OpenScadEvaluation::files`].
    pub file: u32,
    pub line: u32,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Provenance {
    /// The built-in or user module whose call made this node.
    pub call: String,
    /// User-module instantiations enclosing the call, outermost first.
    pub modules: Vec<ModuleCall>,
    pub file: u32,
    pub line: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TransformOp {
    Translate,
    Rotate,
    Scale,
    Mirror,
    Multmatrix,
}

/// How `offset()` turns the outline's corners.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OffsetCorners {
    /// `r`: round.
    Round,
    /// `delta`: a miter.
    Miter,
    /// `delta` with `chamfer`: cut across.
    Chamfer,
}

#[derive(Clone, Debug, PartialEq)]
pub enum CsgKind {
    /// A user module's result, a `for`, `if`, `let`, `children()` or a plain
    /// block: the union of its children.
    Group,
    Union,
    Difference,
    Intersection,
    /// `translate rotate scale mirror multmatrix`: `matrix` is the full 4x4
    /// map (rows), `params` the call's numbers with their references.
    Transform { op: TransformOp, matrix: [[f64; 4]; 4], params: Vec<Num> },
    /// `offset()`: the children's 2D outline moved out by `distance` (in
    /// when negative), its corners turned as `corners` says.
    Offset { distance: f64, corners: OffsetCorners },
    /// `resize(newsize, auto)`: the scale is fixed by the children's extent.
    Resize { size: [f64; 3], auto: [bool; 3] },
    /// `color`: RGBA in 0..1, or `None` for a colour the program left invalid.
    Color { rgba: Option<[f64; 4]> },
    Render,
    Cube { size: [Num; 3], center: bool },
    Sphere { r: Num, resolution: Resolution },
    Cylinder { h: Num, r1: Num, r2: Num, center: bool, resolution: Resolution },
    Polyhedron { points: Vec<[f64; 3]>, faces: Vec<Vec<usize>> },
    Square { size: [Num; 2], center: bool },
    Circle { r: Num, resolution: Resolution },
    /// `paths: None` is the one path through all points in order.
    Polygon { points: Vec<[f64; 2]>, paths: Option<Vec<Vec<usize>>> },
    LinearExtrude { height: Num, center: bool, twist: f64, scale: [f64; 2], direction: [f64; 3], resolution: Resolution },
    RotateExtrude { angle: Num, resolution: Resolution },
    /// `projection()` of the 3D children onto z = 0: with `cut`, their
    /// section by that plane, else their shadow.
    Projection { cut: bool },
    /// `fill()`: the 2D children united, every hole filled.
    Fill,
    /// A built-in this importer does not build yet (`hull`, `minkowski`,
    /// `import` of other files, `text`, ...), kept by name
    /// with its arguments as program text so the history mapping can refuse it
    /// by name.
    Unbuilt { name: String, args: Vec<(Option<String>, String)> },
    /// `import()` of a mesh file: its format, its origin as the resolver
    /// named it, and its bytes.
    Import { format: MeshFormat, file: String, data: Rc<[u8]>, center: bool },
    /// `import()` of a DXF or SVG drawing (2D): its regions, each a set of
    /// closed outlines filled even-odd, the regions united (a DXF drawing is
    /// one region), or why the file was not read; with `center` the drawing
    /// is moved so its bounding box centres on the origin.
    Drawing { file: String, regions: Result<Vec<Vec<super::drawing::DrawingLoop>>, String>, center: bool },
    /// `surface()`: the height map read from `file`, or why it cannot be
    /// built; with `center` the grid is centred on the origin in X and Y.
    Surface { file: String, heights: Result<super::surface::Heights, String>, center: bool },
}

/// The mesh formats `import()` reads, by file extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshFormat {
    Stl,
    Off,
    Obj,
    ThreeMf,
}

impl MeshFormat {
    /// The format a file name's extension names (any letter case).
    pub fn of(path: &str) -> Option<Self> {
        let ext = path.rsplit_once('.')?.1.to_ascii_lowercase();
        match ext.as_str() {
            "stl" => Some(Self::Stl),
            "off" => Some(Self::Off),
            "obj" => Some(Self::Obj),
            "3mf" => Some(Self::ThreeMf),
            _ => None,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct CsgNode {
    pub kind: CsgKind,
    pub children: Vec<CsgNode>,
    pub origin: Provenance,
    /// The `#` modifier: shown highlighted, geometry unchanged.
    pub highlight: bool,
}
