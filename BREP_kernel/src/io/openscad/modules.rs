//! Built-in modules: each call becomes one CSG node with exact parameters.

use std::rc::Rc;

use super::ast::{Instance, Pos};
use super::csg::{CsgKind, CsgNode, MeshFormat, Num, OffsetCorners, Resolution, TransformOp};
use super::eval::{Binding, EResult, Env, Evaluator, Frame};
use super::functions::{cos_deg, sin_deg};
use super::value::Value;

/// Built-ins kept in the tree by name, not built by this importer yet.
const UNBUILT: [&str; 4] = ["hull", "minkowski", "import", "roof"];

/// The parameters of a built-in in the order unnamed arguments fill them, or
/// `None` for one that reads no arguments.
fn parameters(module: &str) -> Option<&'static [&'static str]> {
    Some(match module {
        "cube" | "square" => &["size", "center"],
        "sphere" | "circle" => &["r", "d"],
        "cylinder" => &["h", "r1", "r2", "center", "r", "d", "d1", "d2"],
        "polyhedron" => &["points", "faces", "convexity"],
        "polygon" => &["points", "paths", "convexity"],
        "linear_extrude" => &["height", "v", "scale", "center", "twist", "slices", "segments", "convexity", "h"],
        "rotate_extrude" => &["angle", "start", "convexity", "a"],
        "translate" | "scale" | "mirror" => &["v"],
        "rotate" => &["a", "v"],
        "multmatrix" => &["m"],
        "resize" => &["newsize", "auto", "convexity"],
        "color" => &["c", "alpha"],
        "offset" => &["r", "delta", "chamfer"],
        "projection" => &["cut", "convexity"],
        "text" | "textmetrics" => &["text", "size", "font", "direction", "language", "script", "halign", "valign", "spacing", "em"],
        "fontmetrics" => &["size", "font", "em"],
        "import" => &["file", "layer", "convexity", "origin", "scale", "width", "height", "center", "dpi", "id"],
        "surface" => &["file", "center", "convexity", "invert"],
        _ => return None,
    })
}

type Argument = (Option<String>, Value, Vec<Option<Rc<str>>>);

/// The arguments of one call, each under the name of the parameter it fills.
struct CallArgs {
    items: Vec<Argument>,
}

impl CallArgs {
    /// Gives each argument its parameter as OpenSCAD does, in the order
    /// written: a named one fills its own, an unnamed one the next parameter
    /// not yet named or filled; of two for one parameter the later counts.
    fn bind(ev: &mut Evaluator, pos: Pos, module: &str, items: Vec<Argument>) -> CallArgs {
        let Some(parameters) = parameters(module) else { return CallArgs { items } };
        let mut bound: Vec<Argument> = Vec::with_capacity(items.len());
        let mut named: Vec<String> = Vec::new();
        let mut next = 0;
        for (name, value, refs) in items {
            let name = match name {
                Some(n) if n.starts_with('$') => n,
                Some(n) => {
                    if bound.iter().any(|(b, _, _)| b.as_ref() == Some(&n)) {
                        ev.warn(pos, format!("{module}(): \"{n}\" is given more than once; the last counts"));
                    }
                    // `triangles` is the older name of `faces`.
                    if !parameters.contains(&n.as_str()) && !(module == "polyhedron" && n == "triangles") {
                        ev.warn(pos, format!("{module}(): there is no parameter \"{n}\"; it is left out"));
                        continue;
                    }
                    named.push(n.clone());
                    n
                }
                None => {
                    while parameters.get(next).is_some_and(|p| named.iter().any(|n| n == p)) {
                        next += 1;
                    }
                    let Some(p) = parameters.get(next) else {
                        ev.warn(pos, format!("{module}(): too many arguments without a name; the rest are left out"));
                        continue;
                    };
                    next += 1;
                    p.to_string()
                }
            };
            bound.retain(|(b, _, _)| b.as_ref() != Some(&name));
            bound.push((Some(name), value, refs));
        }
        let args = CallArgs { items: bound };
        // A number or a yes/no that is neither: it counts as left out.
        for (name, value, _) in &args.items {
            let name = name.as_deref().unwrap_or_default();
            let wanted = match name {
                "h" | "r" | "d" | "r1" | "r2" | "d1" | "d2" | "delta" | "angle" | "start" | "twist" | "alpha" | "spacing" | "em" | "dpi" => "a number",
                "size" if matches!(module, "text" | "textmetrics" | "fontmetrics") => "a number",
                "scale" if module == "import" => "a number",
                "a" if module == "rotate_extrude" => "a number",
                "center" | "cut" | "chamfer" | "invert" => "true or false",
                _ => continue,
            };
            if !matches!((wanted, value), (_, Value::Undef) | ("a number", Value::Num(_)) | ("true or false", Value::Bool(_))) {
                let value = value.echo_text();
                ev.warn(pos, format!("{module}(): {name} = {value} is not {wanted}; it counts as left out"));
            }
        }
        args
    }

    fn get(&self, name: &str) -> Option<(&Value, &[Option<Rc<str>>])> {
        self.items.iter().find(|(n, _, _)| n.as_deref() == Some(name)).map(|(_, v, r)| (v, r.as_slice()))
    }

    fn value(&self, name: &str) -> Option<&Value> {
        self.get(name).map(|(v, _)| v).filter(|v| !matches!(v, Value::Undef))
    }

    fn num(&self, name: &str) -> Option<Num> {
        let (v, refs) = self.get(name)?;
        Some(referring(v.num()?, refs, 0))
    }

    /// Only `true` itself counts: `center = 1` does not centre in OpenSCAD.
    fn flag(&self, name: &str) -> bool {
        matches!(self.value(name), Some(Value::Bool(true)))
    }

    /// The text of an argument of any kind, as `str()` writes it.
    fn text(&self, name: &str) -> Option<String> {
        self.value(name).map(Value::str_text)
    }

    /// The argument where it is a string; any other kind counts as left out.
    fn string(&self, name: &str) -> Option<String> {
        match self.value(name) {
            Some(Value::Str(s)) => Some(s.to_string()),
            _ => None,
        }
    }

    /// The vector argument `name` over the default `v`: its leading readable
    /// numbers, and whether it could be read as `v.len()` numbers. When `short`,
    /// one number fewer is read too, all of them or none, and leaves the last
    /// its default. A vector of another length reads nothing.
    fn vector(&self, name: &str, v: &mut [Num], short: bool) -> bool {
        let n = v.len();
        match self.get(name) {
            Some((Value::Vec(items), refs)) if items.len() == n || (short && items.len() + 1 == n && items.iter().all(|x| x.num().is_some())) => {
                for (i, item) in items.iter().enumerate() {
                    let Some(value) = item.num() else { return false };
                    v[i] = referring(value, refs, i);
                }
                true
            }
            _ => false,
        }
    }
}

/// The warning for an argument given that could not be read.
fn unread(ev: &mut Evaluator, pos: Pos, args: &CallArgs, module: &str, name: &str, instead: &str) {
    if let Some(v) = args.value(name) {
        let v = v.echo_text();
        ev.warn(pos, format!("{module}(): {name} = {v} could not be read; {instead}"));
    }
}

/// The number `value` read from place `i` of an argument, with its variable.
fn referring(value: f64, refs: &[Option<Rc<str>>], i: usize) -> Num {
    Num { value, reference: refs.get(i).cloned().flatten().map(|r| r.to_string()), factor: 1.0 }
}

/// Builds the node for built-in `inst`, or `None` when no built-in has its name.
pub fn instantiate(ev: &mut Evaluator, inst: &Instance, env: &Env) -> EResult<Option<CsgNode>> {
    let name = inst.name.as_str();
    let known = matches!(
        name,
        "cube" | "sphere" | "cylinder" | "polyhedron" | "square" | "circle" | "polygon" | "linear_extrude"
            | "rotate_extrude" | "translate" | "rotate" | "scale" | "mirror" | "multmatrix" | "resize" | "color"
            | "render" | "group" | "union" | "difference" | "intersection" | "offset"
            | "surface" | "projection" | "fill" | "text"
    ) || UNBUILT.contains(&name);
    if !known {
        return Ok(None);
    }
    let pos = inst.pos;
    let values = ev.eval_module_args(&inst.args, env)?;
    let items = inst
        .args
        .iter()
        .zip(values)
        .map(|(a, (n, v))| (n, v, ev.arg_references(&a.value, env)))
        .collect();
    let args = CallArgs::bind(ev, pos, name, items);
    // `$` arguments apply to this call and its children.
    let frame = Frame::child(env);
    for (n, v, refs) in &args.items {
        if let Some(n) = n.as_ref().filter(|n| n.starts_with('$')) {
            frame.set(n, Binding { value: v.clone(), reference: refs.first().cloned().flatten() });
        }
    }
    let resolution = Resolution {
        fn_: lookup_num(ev, "$fn", &frame),
        fa: lookup_num(ev, "$fa", &frame),
        fs: lookup_num(ev, "$fs", &frame),
    };
    let mut children = ev.eval_scope(&inst.children, &frame, None)?;
    let kind = 'kind: { match name {
        "cube" => {
            let size = size_num(ev, pos, "cube", &args, 3, false);
            CsgKind::Cube { size: [size[0].clone(), size[1].clone(), size[2].clone()], center: args.flag("center") }
        }
        "sphere" => CsgKind::Sphere { r: radius(&args, "r", "d").unwrap_or(Num::plain(1.0)), resolution },
        "cylinder" => {
            let h = args.num("h").unwrap_or(Num::plain(1.0));
            let r = radius(&args, "r", "d");
            let r1 = radius(&args, "r1", "d1").or_else(|| r.clone()).unwrap_or(Num::plain(1.0));
            let r2 = radius(&args, "r2", "d2").or(r).unwrap_or(Num::plain(1.0));
            CsgKind::Cylinder { h, r1, r2, center: args.flag("center"), resolution }
        }
        "polyhedron" => {
            let points = points::<3>(ev, pos, "polyhedron", args.value("points"));
            // `triangles` is the older name of `faces`.
            let faces = args.value("faces").or_else(|| args.value("triangles"));
            let mut faces = index_lists(ev, pos, "polyhedron", faces, points.len());
            faces.retain(|f| f.len() >= 3);
            CsgKind::Polyhedron { points, faces }
        }
        "square" => {
            let size = size_num(ev, pos, "square", &args, 2, true);
            CsgKind::Square { size: [size[0].clone(), size[1].clone()], center: args.flag("center") }
        }
        "circle" => CsgKind::Circle { r: radius(&args, "r", "d").unwrap_or(Num::plain(1.0)), resolution },
        "polygon" => {
            let points = points::<2>(ev, pos, "polygon", args.value("points"));
            // Paths that name no list at all are as if left out: every point in turn.
            let paths = Some(index_lists(ev, pos, "polygon", args.value("paths"), points.len())).filter(|p| !p.is_empty());
            CsgKind::Polygon { points, paths }
        }
        "linear_extrude" => {
            // `v` is a vector of 3 numbers: the direction, and the length when no
            // height is given.
            let mut v = vec![Num::plain(0.0), Num::plain(0.0), Num::plain(1.0)];
            let directed = args.value("v").is_some();
            if !args.vector("v", &mut v, false) {
                unread(ev, pos, &args, "linear_extrude", "v", "what could not be read of it is that of [0, 0, 1]");
            }
            let length = (v[0].value * v[0].value + v[1].value * v[1].value + v[2].value * v[2].value).sqrt();
            // `h` is the manual's alias of `height`, which wins.
            let named = if args.value("height").is_some() { "height" } else { "h" };
            let mut height = match args.num(named).filter(|h| h.value.is_finite()) {
                Some(h) => h,
                None if args.value(named).is_some() => {
                    unread(ev, pos, &args, "linear_extrude", named, "the height is 100");
                    Num::plain(100.0)
                }
                None if directed => Num::plain(length),
                None => Num::plain(100.0),
            };
            // A slanted extrusion is the straight one as high, each level moved
            // over by the slant: (x, y, z) to (x + sx z, y + sy z, z).
            let mut slant = [0.0, 0.0];
            if length.is_finite() && v[2].value > 0.0 {
                if v[0].value != 0.0 || v[1].value != 0.0 {
                    slant = [v[0].value / v[2].value, v[1].value / v[2].value];
                    height = height.times(v[2].value / length);
                }
            } else {
                ev.warn(pos, "linear_extrude(): v does not lead up; it makes nothing");
                height = Num::plain(0.0);
            }
            let scale = match args.value("scale") {
                None => [1.0, 1.0],
                Some(Value::Num(s)) if s.is_finite() => [*s, *s],
                Some(v) => match v.numbers().filter(|s| s.len() == 2 && s.iter().all(|x| x.is_finite())) {
                    Some(s) => [s[0], s[1]],
                    None => {
                        unread(ev, pos, &args, "linear_extrude", "scale", "it is 1");
                        [1.0, 1.0]
                    }
                },
            };
            let kind = CsgKind::LinearExtrude {
                height,
                center: args.flag("center"),
                twist: args.num("twist").map(|n| n.value).filter(|t| t.is_finite()).unwrap_or(0.0),
                scale,
                slices: args.num("slices").map(|n| n.value).filter(|n| n.is_finite()),
                segments: args.num("segments").map(|n| n.value).filter(|n| n.is_finite()),
                resolution,
            };
            if slant == [0.0, 0.0] {
                kind
            } else {
                let upright = CsgNode { kind, children, origin: ev.provenance(name, pos), highlight: false };
                children = vec![upright];
                let mut matrix = identity();
                matrix[0][2] = slant[0];
                matrix[1][2] = slant[1];
                CsgKind::Transform { op: TransformOp::Multmatrix, matrix, params: Vec::new() }
            }
        }
        "rotate_extrude" => {
            // `a` is an alias of `angle`, which wins; what is no number is a full turn.
            let angle = match (args.value("angle"), args.value("a")) {
                (Some(_), other) => {
                    if other.is_some() {
                        ev.warn(pos, "rotate_extrude(): \"a\" is left out, as \"angle\" is given too");
                    }
                    args.num("angle")
                }
                (None, _) => args.num("a"),
            };
            let kind = CsgKind::RotateExtrude { angle: angle.clone().unwrap_or(Num::plain(360.0)), resolution };
            // `start` turns where a part of a turn begins; a full turn is
            // round, the same from anywhere.
            let start = args.num("start").filter(|s| s.value.is_finite() && s.value != 0.0);
            match (angle.filter(|a| a.value.abs() < 360.0), start) {
                (Some(_), Some(start)) => {
                    let turned = CsgNode { kind, children, origin: ev.provenance(name, pos), highlight: false };
                    children = vec![turned];
                    let matrix = axis_rotation(2, start.value);
                    CsgKind::Transform { op: TransformOp::Rotate, matrix, params: vec![Num::plain(0.0), Num::plain(0.0), start] }
                }
                _ => kind,
            }
        }
        "translate" => {
            let mut v = vec![Num::plain(0.0); 3];
            if !args.vector("v", &mut v, true) || v.iter().any(|n| !n.value.is_finite()) {
                unread(ev, pos, &args, "translate", "v", "nothing is moved");
                v = vec![Num::plain(0.0); 3];
            }
            let m = translation([v[0].value, v[1].value, v[2].value]);
            CsgKind::Transform { op: TransformOp::Translate, matrix: m, params: v }
        }
        "rotate" => rotate(ev, &args, pos),
        "scale" => {
            let mut v = vec![Num::plain(1.0); 3];
            if let Some(all) = args.num("v") {
                v = vec![all; 3];
            } else if !args.vector("v", &mut v, true) {
                unread(ev, pos, &args, "scale", "v", "the scale of a side not read is 1");
            }
            let mut m = identity();
            for i in 0..3 {
                m[i][i] = v[i].value;
            }
            CsgKind::Transform { op: TransformOp::Scale, matrix: m, params: v }
        }
        "mirror" => {
            // The mirror's normal is X unless given.
            let mut v = vec![Num::plain(1.0), Num::plain(0.0), Num::plain(0.0)];
            if !args.vector("v", &mut v, true) {
                unread(ev, pos, &args, "mirror", "v", "what could not be read of it is that of [1, 0, 0]");
            }
            let n = [v[0].value, v[1].value, v[2].value];
            let len2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
            let mut m = identity();
            if len2 != 0.0 {
                for i in 0..3 {
                    for j in 0..3 {
                        m[i][j] -= 2.0 * n[i] * n[j] / len2;
                    }
                }
            }
            CsgKind::Transform { op: TransformOp::Mirror, matrix: m, params: v }
        }
        "multmatrix" => {
            let mut m = identity();
            if let Some(Value::Vec(rows)) = args.value("m") {
                for (i, row) in rows.iter().take(4).enumerate() {
                    let Value::Vec(row) = row else { continue };
                    for (j, x) in row.iter().take(4).enumerate() {
                        m[i][j] = x.num().unwrap_or(m[i][j]);
                    }
                }
            }
            // Of the last row only its last number counts: it divides the rest.
            let divisor = m[3][3];
            if m[3][..3] != [0.0; 3] {
                ev.warn(pos, "multmatrix(): of the last row only the last number counts");
            }
            m[3] = [0.0, 0.0, 0.0, 1.0];
            for x in m.iter_mut().take(3).flatten() {
                *x /= divisor;
            }
            CsgKind::Transform { op: TransformOp::Multmatrix, matrix: m, params: Vec::new() }
        }
        "resize" => {
            // `newsize` is a vector; a single number sizes nothing.
            let size = match args.value("newsize") {
                Some(Value::Vec(v)) => [0, 1, 2].map(|i| v.get(i).and_then(Value::num).filter(|x| !x.is_nan()).unwrap_or(0.0)),
                _ => [0.0; 3],
            };
            let auto = match args.value("auto") {
                Some(Value::Vec(v)) => {
                    let mut a = [false; 3];
                    for (i, x) in v.iter().take(3).enumerate() {
                        a[i] = x.truthy();
                    }
                    a
                }
                Some(v) => [matches!(v, Value::Bool(true)); 3],
                None => [false; 3],
            };
            if size.contains(&f64::INFINITY) {
                ev.warn(pos, "resize(): a size is not finite; it makes nothing");
                children.clear();
                            break 'kind CsgKind::Group;
            }
            CsgKind::Resize { size, auto }
        }
        "color" => {
            let alpha = args.value("alpha").and_then(Value::num);
            let rgba = color(args.value("c"), alpha);
            if rgba.is_none() {
                ev.warn(pos, "color() parameter could not be read; no colour applied");
            }
            CsgKind::Color { rgba }
        }
        // `r` rounds and wins over `delta` (a warning); with neither, r = 1.
        "offset" => {
            let r = args.num("r").map(|n| n.value);
            let delta = args.num("delta").map(|n| n.value);
            if r.or(delta).is_some_and(|d| !d.is_finite()) {
                ev.warn(pos, "offset(): the distance is not finite; it makes nothing");
                children.clear();
                            break 'kind CsgKind::Group;
            }
            match (r, delta) {
                (Some(r), delta) => {
                    if delta.is_some() {
                        ev.warn(pos, "offset(): \"delta\" is left out, as \"r\" is given too");
                    }
                    CsgKind::Offset { distance: r, corners: OffsetCorners::Round }
                }
                (None, Some(d)) => CsgKind::Offset {
                    distance: d,
                    corners: if args.flag("chamfer") { OffsetCorners::Chamfer } else { OffsetCorners::Miter },
                },
                (None, None) => CsgKind::Offset { distance: 1.0, corners: OffsetCorners::Round },
            }
        }
        "projection" => CsgKind::Projection { cut: args.flag("cut") },
        "fill" => CsgKind::Fill,
        "text" => text(ev, &args, pos),
        "render" => CsgKind::Render,
        "group" => CsgKind::Group,
        "union" => CsgKind::Union,
        "difference" => CsgKind::Difference,
        "intersection" => CsgKind::Intersection,
        "import" if mesh_import(&args).is_some() => {
            let (path, format) = mesh_import(&args).expect("checked");
            let center = args.flag("center");
            match ev.load_data(&path, pos) {
                Some((file, data)) => CsgKind::Import { format, file, data, center },
                // Unreadable: a warning, and the import makes nothing.
                None => CsgKind::Group,
            }
        }
        // An import of no file, or of a drawing that cannot be read, makes
        // nothing with a warning, as the reference does. DXF and SVG
        // drawings are read; other drawings are not built yet.
        "import" => match args.value("file") {
            Some(Value::Str(path)) => {
                let path = path.to_string();
                let lower = path.to_ascii_lowercase();
                let center = args.flag("center");
                match ev.load_data(&path, pos) {
                    Some((file, data)) if lower.ends_with(".dxf") => {
                        let mut origin = vec![Num::plain(0.0); 2];
                        if !args.vector("origin", &mut origin, false) {
                            unread(ev, pos, &args, "import", "origin", "it is [0, 0]");
                            origin = vec![Num::plain(0.0); 2];
                        }
                        let placement = super::dxf::DrawingPlacement {
                            // An empty name is every layer.
                            layer: args.text("layer").filter(|l| !l.is_empty()),
                            origin: [origin[0].value, origin[1].value],
                            scale: args.num("scale").map(|n| n.value).filter(|s| *s > 0.0 || s.is_nan()).unwrap_or(1.0),
                        };
                        if !(placement.scale.is_finite() && placement.origin.iter().all(|x| x.is_finite())) {
                            ev.warn(pos, format!("import of '{path}': origin or scale is not finite; it makes nothing"));
                            children.clear();
                            break 'kind CsgKind::Group;
                        }
                        let regions = super::dxf::read_dxf(&String::from_utf8_lossy(&data), &placement).map(|(loops, warnings)| {
                            for warning in warnings {
                                ev.warn(pos, format!("import of '{path}': {warning}"));
                            }
                            vec![loops]
                        });
                        CsgKind::Drawing { file, regions, center }
                    }
                    Some((file, data)) if lower.ends_with(".svg") => {
                        let dpi = args.num("dpi").map_or(72.0, |n| n.value);
                        if dpi.is_nan() {
                            ev.warn(pos, format!("import of '{path}': dpi is not a number; it makes nothing"));
                            children.clear();
                            break 'kind CsgKind::Group;
                        }
                        if dpi < 0.001 {
                            ev.warn(pos, format!("import of '{path}': dpi is less than 0.001; 72 is used"));
                        }
                        let placement = super::svg::SvgPlacement {
                            id: args.text("id"),
                            layer: args.text("layer"),
                            dpi: if dpi < 0.001 { 72.0 } else { dpi },
                        };
                        let regions = super::svg::read_svg(&String::from_utf8_lossy(&data), &placement).map(|(regions, warnings)| {
                            for warning in warnings {
                                ev.warn(pos, format!("import of '{path}': {warning}"));
                            }
                            regions
                        });
                        CsgKind::Drawing { file, regions, center }
                    }
                    Some(_) => CsgKind::Unbuilt {
                        name: "import".to_string(),
                        args: args.items.iter().map(|(n, v, _)| (n.clone(), v.echo_text())).collect(),
                    },
                    None => CsgKind::Group,
                }
            }
            _ => {
                ev.warn(pos, "import() names no file; it makes nothing");
                CsgKind::Group
            }
        },
        "surface" => match args.value("file") {
            Some(Value::Str(path)) => {
                let path = path.to_string();
                match ev.load_data(&path, pos) {
                    Some((file, data)) => match super::surface::read_surface(&data, args.flag("invert")) {
                        Ok(heights) => CsgKind::Surface { file, heights: Ok(heights), center: args.flag("center") },
                        Err(super::surface::SurfaceUnread::Unbuilt(why)) => CsgKind::Surface { file, heights: Err(why), center: false },
                        Err(super::surface::SurfaceUnread::Nothing(why)) => {
                            ev.warn(pos, format!("surface() of '{path}': {why}; it makes nothing"));
                            CsgKind::Group
                        }
                    },
                    None => CsgKind::Group,
                }
            }
            _ => {
                ev.warn(pos, "surface() names no file; it makes nothing");
                CsgKind::Group
            }
        },
        other => CsgKind::Unbuilt {
            name: other.to_string(),
            args: args.items.iter().map(|(n, v, _)| (n.clone(), v.echo_text())).collect(),
        },
    } };
    note_lost_variables(ev, &args, &kind, &children);
    Ok(Some(CsgNode { kind, children, origin: ev.provenance(name, pos), highlight: false }))
}

/// A variable given to an argument and not kept in the node (a scale, an
/// offset, `$fn`, a direction, ...) counts as computed on: no feature follows
/// it, so the import writes its number and says so.
fn note_lost_variables(ev: &Evaluator, args: &CallArgs, kind: &CsgKind, children: &[CsgNode]) {
    // A `start` or a slant stands around the node it moves.
    let inner = match children {
        [only] if matches!(kind, CsgKind::Transform { .. }) && matches!(only.kind, CsgKind::LinearExtrude { .. } | CsgKind::RotateExtrude { .. }) => {
            only.kind.numbers()
        }
        _ => Vec::new(),
    };
    let kept: Vec<&str> = kind.numbers().into_iter().chain(inner).filter_map(|n| n.reference.as_deref()).collect();
    let mut wanted: Vec<&Rc<str>> = Vec::new();
    for (name, _, refs) in &args.items {
        let name = name.as_deref().unwrap_or_default();
        // These say nothing of the shape, or how fine to draw it (but the
        // steps of a twist are its shape); other `$`
        // variables are the children's to use.
        let steps = matches!(name, "slices" | "segments") && !matches!(kind, CsgKind::LinearExtrude { twist, .. } if *twist != 0.0);
        if steps || matches!(name, "convexity" | "width" | "language") {
            continue;
        }
        for variable in refs.iter().flatten() {
            if matches!(name, "$fn" | "$fa" | "$fs") {
                ev.note_computed(variable);
            } else if !name.starts_with('$') {
                wanted.push(variable);
            }
        }
    }
    for variable in &wanted {
        let count = |names: &mut dyn Iterator<Item = &str>| names.filter(|n| **n == ***variable).count();
        if count(&mut kept.iter().copied()) < count(&mut wanted.iter().map(|w| &***w)) {
            ev.note_computed(variable);
        }
    }
}

/// `text(text, size, font, direction, language, script, halign, valign,
/// spacing, em)`: the string laid out in the font the program names (one it
/// loaded with `use`, else one where the import runs, else the host's
/// fallback, named in a warning). `$fn` and its kin only say how OpenSCAD
/// flattens the curves; the outlines here are exact.
fn text(ev: &mut Evaluator, args: &CallArgs, pos: Pos) -> CsgKind {
    let (content, layout) = text_arguments(ev, args, pos, "text");
    let em = args.num("em");
    let measures: Vec<Num> = [args.num("size"), args.num("spacing"), em.clone()].into_iter().flatten().collect();
    if content.is_empty() {
        return CsgKind::Text { regions: Ok(Vec::new()), measures };
    }
    if !(layout.size.is_finite() && layout.size != 0.0 && layout.spacing.is_finite()) || (em.is_none() && args.value("em").is_some()) {
        ev.warn(pos, "text(): size, em and spacing must be finite numbers and the size not 0; it makes nothing");
        return CsgKind::Text { regions: Ok(Vec::new()), measures };
    }
    let regions = match ev.font(args.string("font").as_deref().unwrap_or(""), pos) {
        Ok(font) => super::text::lay_out(&font, &content, &layout),
        Err(super::eval::FontMissing::Unreadable) => Ok(Vec::new()),
        Err(super::eval::FontMissing::None) => Err("no font to draw text with (none is named that is present, and there is no fallback font)".to_string()),
    };
    CsgKind::Text { regions, measures }
}

/// The string and the layout of a call to `text()` or `textmetrics()`.
fn text_arguments(ev: &mut Evaluator, args: &CallArgs, pos: Pos, call: &str) -> (String, super::text::TextLayout) {
    use super::text::{TextDirection, TextHAlign, TextLayout, TextVAlign};
    let content = match args.value("text") {
        Some(Value::Str(s)) => s.to_string(),
        _ => {
            unread(ev, pos, args, call, "text", "it makes nothing");
            String::new()
        }
    };
    let mut choice = |name: &str, default: &str, known: &[&str]| -> String {
        match args.string(name) {
            Some(v) if known.contains(&v.as_str()) => v,
            Some(v) => {
                ev.warn(pos, format!("{call}(): {name} = \"{v}\" is not one of {}; \"{default}\" used", known.join(", ")));
                default.to_string()
            }
            None => default.to_string(),
        }
    };
    let direction = match choice("direction", "ltr", &["ltr", "rtl", "ttb", "btt"]).as_str() {
        "rtl" => TextDirection::RightToLeft,
        "ttb" => TextDirection::TopToBottom,
        "btt" => TextDirection::BottomToTop,
        _ => TextDirection::LeftToRight,
    };
    // A column is centred across unless the program says otherwise.
    let column = matches!(direction, TextDirection::TopToBottom | TextDirection::BottomToTop);
    let halign = match choice("halign", if column { "center" } else { "left" }, &["left", "center", "right"]).as_str() {
        "center" => TextHAlign::Center,
        "right" => TextHAlign::Right,
        _ => TextHAlign::Left,
    };
    let valign = match choice("valign", "baseline", &["top", "center", "baseline", "bottom"]).as_str() {
        "top" => TextVAlign::Top,
        "center" => TextVAlign::Center,
        "bottom" => TextVAlign::Bottom,
        _ => TextVAlign::Baseline,
    };
    // OpenSCAD names a script in full ("latin") or by its four-letter code.
    let script = match args.string("script").map(|s| s.to_ascii_lowercase()) {
        None => *b"latn",
        Some(s) if s == "latin" => *b"latn",
        Some(s) => {
            let mut tag = *b"    ";
            for (t, b) in tag.iter_mut().zip(s.bytes()) {
                *t = b;
            }
            tag
        }
    };
    let layout = TextLayout {
        size: text_size(args),
        spacing: args.num("spacing").map_or(1.0, |n| n.value),
        direction,
        halign,
        valign,
        script,
    };
    (content, layout)
}

/// The size of a text. `em`, the height of the font's em square, wins over
/// `size`: a size of 1 is an em of 100 / 72.
fn text_size(args: &CallArgs) -> f64 {
    args.num("em").map(|n| n.value * 0.72).or_else(|| args.num("size").map(|n| n.value)).unwrap_or(10.0)
}

/// `textmetrics()`, with the arguments of `text()`: the box, reach and
/// advance of the text those would draw. `fontmetrics(size, font, em)`: the
/// font's heights and its name. Undef where the font's name cannot be read;
/// a text or font that OpenSCAD may measure and this importer cannot is
/// recorded, so that a solid built after the call is refused.
pub fn measured(ev: &mut Evaluator, function: &str, args: &[(Option<String>, Value)], pos: Pos) -> Value {
    let args = CallArgs::bind(ev, pos, function, args.iter().map(|(n, v)| (n.clone(), v.clone(), Vec::new())).collect());
    let pair = |p: [f64; 2]| Value::vec(p.map(Value::Num).to_vec());
    let object = |entries: Vec<(&str, Value)>| Value::Object(Rc::new(super::object::Object::of(entries)));
    let asked = (function == "textmetrics").then(|| text_arguments(ev, &args, pos, function));
    let read = match ev.font(args.string("font").as_deref().unwrap_or(""), pos) {
        Err(super::eval::FontMissing::Unreadable) => return Value::Undef,
        Err(super::eval::FontMissing::None) => Err("there is no font to measure".to_string()),
        Ok(font) => match asked {
            Some((text, layout)) => super::text::measure(&font, &text, &layout).map(|m| {
                object(vec![
                    ("position", pair(m.position)),
                    ("size", pair(m.size)),
                    ("ascent", Value::Num(m.ascent)),
                    ("descent", Value::Num(m.descent)),
                    ("offset", pair(m.offset)),
                    ("advance", pair(m.advance)),
                ])
            }),
            None => super::text::font_measures(&font, text_size(&args)).map(|m| {
                let heights = |[ascent, descent]: [f64; 2]| object(vec![("ascent", Value::Num(ascent)), ("descent", Value::Num(descent))]);
                let (family, style) = super::text::font_names(&font).unwrap_or_default();
                let font = object(vec![("family", Value::Str(family.into())), ("style", Value::Str(style.into()))]);
                object(vec![("nominal", heights(m.nominal)), ("max", heights(m.max)), ("interline", Value::Num(m.interline)), ("font", font)])
            }),
        },
    };
    read.unwrap_or_else(|why| {
        ev.unread_value(pos, format!("{function}(): {why}; it reads as undef"));
        Value::Undef
    })
}

/// The file and format of an `import()` of a mesh file (STL, OFF, OBJ, 3MF);
/// only `center` says anything more about one.
fn mesh_import(args: &CallArgs) -> Option<(String, MeshFormat)> {
    let Some(Value::Str(path)) = args.value("file") else { return None };
    Some((path.to_string(), MeshFormat::of(path)?))
}

fn lookup_num(ev: &Evaluator, name: &str, env: &Env) -> f64 {
    ev.lookup(name, env).and_then(|b| b.value.num()).unwrap_or(0.0)
}

/// `r`, or half of `d`.
fn radius(args: &CallArgs, r: &str, d: &str) -> Option<Num> {
    if let Some(diameter) = args.num(d) {
        return Some(diameter.times(0.5));
    }
    args.num(r)
}

/// The `size` of `cube` and `square`: a number for every side, or a vector of
/// exactly `n` numbers; a missing size is 1. Anything else warns and keeps the
/// default 1 where it could not be read: the whole size for a vector of the
/// wrong length, and for `square` (`all_or_nothing`) any unreadable side; for
/// `cube` the sides from the first unreadable one on.
fn size_num(ev: &mut Evaluator, pos: Pos, call: &str, args: &CallArgs, n: usize, all_or_nothing: bool) -> Vec<Num> {
    let mut size = vec![Num::plain(1.0); n];
    match args.get("size") {
        None | Some((Value::Undef, _)) => {}
        Some((Value::Num(x), refs)) => size = vec![referring(*x, refs, 0); n],
        Some((value, refs)) => {
            let items = match value {
                Value::Vec(items) if items.len() == n => items.as_slice(),
                _ => &[],
            };
            let read = items.iter().take_while(|v| v.num().is_some()).count();
            if read == n {
                for (i, v) in items.iter().enumerate() {
                    size[i] = referring(v.num().unwrap_or(1.0), refs, i);
                }
            } else {
                if !all_or_nothing {
                    for (i, v) in items.iter().take(read).enumerate() {
                        size[i] = referring(v.num().unwrap_or(1.0), refs, i);
                    }
                }
                ev.warn(pos, format!("{call}() size could not be read as a number or {n} numbers; an unread side is 1"));
            }
        }
    }
    size
}

fn identity() -> [[f64; 4]; 4] {
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

fn translation(v: [f64; 3]) -> [[f64; 4]; 4] {
    let mut m = identity();
    for i in 0..3 {
        m[i][3] = v[i];
    }
    m
}

fn multiply(a: &[[f64; 4]; 4], b: &[[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    m
}

fn axis_rotation(axis: usize, degrees: f64) -> [[f64; 4]; 4] {
    let (s, c) = (sin_deg(degrees), cos_deg(degrees));
    let mut m = identity();
    let (i, j) = match axis {
        0 => (1, 2),
        1 => (2, 0),
        _ => (0, 1),
    };
    m[i][i] = c;
    m[i][j] = -s;
    m[j][i] = s;
    m[j][j] = c;
    m
}

/// `rotate(a = [x, y, z])` turns about X, then Y, then Z; `rotate(a, v)`
/// turns `a` degrees about the axis `v`; a plain number turns about Z.
fn rotate(ev: &mut Evaluator, args: &CallArgs, pos: Pos) -> CsgKind {
    let turns = |angles: Vec<Num>| {
        let turn = |i: usize| axis_rotation(i, angles[i].value);
        (multiply(&turn(2), &multiply(&turn(1), &turn(0))), angles)
    };
    let (matrix, params) = match args.get("a") {
        Some((Value::Vec(items), refs)) => {
            // An angle that is no number is taken from the one after it.
            let mut angles = vec![Num::plain(0.0); 3];
            for i in (0..items.len().min(3)).rev() {
                angles[i] = match items[i].num() {
                    Some(value) => referring(value, refs, i),
                    None => Num::plain(angles.get(i + 1).map_or(0.0, |n| n.value)),
                };
            }
            if items.is_empty() || items.len() > 3 || items.iter().any(|v| v.num().is_none()) {
                unread(ev, pos, args, "rotate", "a", "it turns by what could be read of it");
            }
            if args.value("v").is_some() {
                ev.warn(pos, "rotate(): \"v\" is left out, as \"a\" is a vector");
            }
            turns(angles)
        }
        Some((Value::Num(deg), refs)) if deg.is_finite() => {
            let mut v = vec![Num::plain(0.0), Num::plain(0.0), Num::plain(1.0)];
            if !args.vector("v", &mut v, true) {
                unread(ev, pos, args, "rotate", "v", "what could not be read of it is that of [0, 0, 1]");
            } else if matches!(args.value("v"), Some(Value::Vec(items)) if items.len() == 2) {
                v[2] = Num::plain(0.0);
            }
            let (x, y, z) = (v[0].value, v[1].value, v[2].value);
            let len = (x * x + y * y + z * z).sqrt();
            let angle = referring(*deg, refs, 0);
            // About a coordinate axis it is that one angle of three.
            let along = (0..3).find(|&i| v[i].value > 0.0 && (0..3).all(|j| j == i || v[j].value == 0.0));
            if let Some(i) = along.filter(|_| len.is_finite()) {
                let mut angles = vec![Num::plain(0.0); 3];
                angles[i] = angle;
                turns(angles)
            } else if len == 0.0 || len.is_nan() {
                (identity(), Vec::new())
            } else {
                let (x, y, z) = (x / len, y / len, z / len);
                let (s, c) = (sin_deg(*deg), cos_deg(*deg));
                let t = 1.0 - c;
                let mut m = identity();
                m[0][0] = t * x * x + c;
                m[0][1] = t * x * y - s * z;
                m[0][2] = t * x * z + s * y;
                m[1][0] = t * x * y + s * z;
                m[1][1] = t * y * y + c;
                m[1][2] = t * y * z - s * x;
                m[2][0] = t * x * z - s * y;
                m[2][1] = t * y * z + s * x;
                m[2][2] = t * z * z + c;
                (m, vec![angle])
            }
        }
        _ => {
            unread(ev, pos, args, "rotate", "a", "nothing is turned");
            (identity(), Vec::new())
        }
    };
    CsgKind::Transform { op: TransformOp::Rotate, matrix, params }
}

/// The points of a polygon or polyhedron: `N` finite numbers each (a
/// polyhedron's third may be left out). One that is not that still counts, so
/// the ones after it keep their places.
fn points<const N: usize>(ev: &mut Evaluator, pos: Pos, module: &str, v: Option<&Value>) -> Vec<[f64; N]> {
    let Some(Value::Vec(items)) = v else { return Vec::new() };
    let mut out = Vec::with_capacity(items.len());
    for (i, item) in items.iter().enumerate() {
        let mut p = [0.0; N];
        match item.numbers() {
            Some(n) if (n.len() == N || (N == 3 && n.len() == 2)) && n.iter().all(|x| x.is_finite()) => p[..n.len()].copy_from_slice(&n),
            // OpenSCAD puts it at the origin, which leaves a polyhedron folded
            // through it: that one is left out whole, by its corner here.
            _ if N == 3 => p = [f64::NAN; N],
            _ => ev.warn(pos, format!("{module}(): point {i} could not be read; it is the origin")),
        }
        out.push(p);
    }
    out
}

/// Lists of point numbers (polygon paths, polyhedron faces). What is no list,
/// no number, or the number of no point is left out with a warning.
fn index_lists(ev: &mut Evaluator, pos: Pos, module: &str, v: Option<&Value>, points: usize) -> Vec<Vec<usize>> {
    let mut left_out = 0;
    let mut out = Vec::new();
    match v {
        None => {}
        Some(Value::Vec(lists)) => {
            for list in lists.iter() {
                let Value::Vec(list) = list else {
                    left_out += 1;
                    continue;
                };
                let read = |x: &Value| x.num().filter(|x| *x > -1.0 && *x < points as f64).map(|x| x as usize);
                let kept: Vec<usize> = list.iter().filter_map(read).collect();
                left_out += list.len() - kept.len();
                out.push(kept);
            }
        }
        Some(_) => left_out += 1,
    }
    if left_out > 0 {
        ev.warn(pos, format!("{module}(): {left_out} entries that name no point are left out"));
    }
    out
}

/// A colour argument: a vector `[r, g, b(, a)]` in 0..1, a name, or `#rgb`,
/// `#rgba`, `#rrggbb`, `#rrggbbaa`; `alpha` overrides the alpha.
fn color(c: Option<&Value>, alpha: Option<f64>) -> Option<[f64; 4]> {
    let mut rgba = match c? {
        Value::Vec(v) => {
            let n = v.iter().map(|x| x.num().filter(|x| x.is_finite())).collect::<Option<Vec<f64>>>()?;
            match n.len() {
                3 => [n[0], n[1], n[2], 1.0],
                4 => [n[0], n[1], n[2], n[3]],
                _ => return None,
            }
        }
        Value::Str(s) => named_or_hex(s)?,
        _ => return None,
    };
    if let Some(a) = alpha {
        rgba[3] = a;
    }
    Some(rgba)
}

fn named_or_hex(s: &str) -> Option<[f64; 4]> {
    if let Some(hex) = s.strip_prefix('#') {
        let digits: Vec<u32> = hex.chars().map(|c| c.to_digit(16)).collect::<Option<_>>()?;
        let channel = |hi: u32, lo: u32| (hi * 16 + lo) as f64 / 255.0;
        return match digits.len() {
            3 | 4 => {
                let mut out = [1.0; 4];
                for (i, d) in digits.iter().enumerate() {
                    out[i] = channel(*d, *d);
                }
                Some(out)
            }
            6 | 8 => {
                let mut out = [1.0; 4];
                for i in 0..digits.len() / 2 {
                    out[i] = channel(digits[2 * i], digits[2 * i + 1]);
                }
                Some(out)
            }
            _ => None,
        };
    }
    let lower = s.to_ascii_lowercase();
    if lower == "transparent" {
        return Some([0.0, 0.0, 0.0, 0.0]);
    }
    let mut words = SVG_COLOURS.split_whitespace();
    while let (Some(name), Some(hex)) = (words.next(), words.next()) {
        if name == lower {
            return named_or_hex(&format!("#{hex}"));
        }
    }
    None
}

/// The SVG 1.1 / CSS colour keywords and their sRGB values.
const SVG_COLOURS: &str = "aliceblue f0f8ff antiquewhite faebd7 aqua 00ffff aquamarine 7fffd4 azure f0ffff \
beige f5f5dc bisque ffe4c4 black 000000 blanchedalmond ffebcd blue 0000ff blueviolet 8a2be2 brown a52a2a \
burlywood deb887 cadetblue 5f9ea0 chartreuse 7fff00 chocolate d2691e coral ff7f50 cornflowerblue 6495ed \
cornsilk fff8dc crimson dc143c cyan 00ffff darkblue 00008b darkcyan 008b8b darkgoldenrod b8860b darkgray a9a9a9 \
darkgreen 006400 darkgrey a9a9a9 darkkhaki bdb76b darkmagenta 8b008b darkolivegreen 556b2f darkorange ff8c00 \
darkorchid 9932cc darkred 8b0000 darksalmon e9967a darkseagreen 8fbc8f darkslateblue 483d8b darkslategray 2f4f4f \
darkslategrey 2f4f4f darkturquoise 00ced1 darkviolet 9400d3 deeppink ff1493 deepskyblue 00bfff dimgray 696969 \
dimgrey 696969 dodgerblue 1e90ff firebrick b22222 floralwhite fffaf0 forestgreen 228b22 fuchsia ff00ff \
gainsboro dcdcdc ghostwhite f8f8ff gold ffd700 goldenrod daa520 gray 808080 grey 808080 green 008000 \
greenyellow adff2f honeydew f0fff0 hotpink ff69b4 indianred cd5c5c indigo 4b0082 ivory fffff0 khaki f0e68c \
lavender e6e6fa lavenderblush fff0f5 lawngreen 7cfc00 lemonchiffon fffacd lightblue add8e6 lightcoral f08080 \
lightcyan e0ffff lightgoldenrodyellow fafad2 lightgray d3d3d3 lightgreen 90ee90 lightgrey d3d3d3 lightpink ffb6c1 \
lightsalmon ffa07a lightseagreen 20b2aa lightskyblue 87cefa lightslategray 778899 lightslategrey 778899 \
lightsteelblue b0c4de lightyellow ffffe0 lime 00ff00 limegreen 32cd32 linen faf0e6 magenta ff00ff maroon 800000 \
mediumaquamarine 66cdaa mediumblue 0000cd mediumorchid ba55d3 mediumpurple 9370db mediumseagreen 3cb371 \
mediumslateblue 7b68ee mediumspringgreen 00fa9a mediumturquoise 48d1cc mediumvioletred c71585 midnightblue 191970 \
mintcream f5fffa mistyrose ffe4e1 moccasin ffe4b5 navajowhite ffdead navy 000080 oldlace fdf5e6 olive 808000 \
olivedrab 6b8e23 orange ffa500 orangered ff4500 orchid da70d6 palegoldenrod eee8aa palegreen 98fb98 \
paleturquoise afeeee palevioletred db7093 papayawhip ffefd5 peachpuff ffdab9 peru cd853f pink ffc0cb plum dda0dd \
powderblue b0e0e6 purple 800080 rebeccapurple 663399 red ff0000 rosybrown bc8f8f royalblue 4169e1 saddlebrown 8b4513 \
salmon fa8072 sandybrown f4a460 seagreen 2e8b57 seashell fff5ee sienna a0522d silver c0c0c0 skyblue 87ceeb \
slateblue 6a5acd slategray 708090 slategrey 708090 snow fffafa springgreen 00ff7f steelblue 4682b4 tan d2b48c \
teal 008080 thistle d8bfd8 tomato ff6347 turquoise 40e0d0 violet ee82ee wheat f5deb3 white ffffff whitesmoke f5f5f5 \
yellow ffff00 yellowgreen 9acd32";
