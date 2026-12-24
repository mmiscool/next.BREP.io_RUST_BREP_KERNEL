//! Built-in modules: each call becomes one CSG node with exact parameters.

use std::rc::Rc;

use super::ast::{Instance, Pos};
use super::csg::{CsgKind, CsgNode, MeshFormat, Num, OffsetCorners, Resolution, TransformOp};
use super::eval::{Binding, EResult, Env, Evaluator, Frame};
use super::functions::{cos_deg, sin_deg};
use super::value::Value;

/// Built-ins kept in the tree by name, not built by this importer yet.
const UNBUILT: [&str; 5] = ["hull", "minkowski", "import", "text", "roof"];

struct CallArgs {
    items: Vec<(Option<String>, Value, Vec<Option<Rc<str>>>)>,
}

impl CallArgs {
    fn get(&self, name: &str, position: Option<usize>) -> Option<(&Value, &[Option<Rc<str>>])> {
        self.items
            .iter()
            .find(|(n, _, _)| n.as_deref() == Some(name))
            .or_else(|| position.and_then(|p| self.items.iter().filter(|(n, _, _)| n.is_none()).nth(p)))
            .map(|(_, v, r)| (v, r.as_slice()))
    }

    fn value(&self, name: &str, position: Option<usize>) -> Option<&Value> {
        self.get(name, position).map(|(v, _)| v).filter(|v| !matches!(v, Value::Undef))
    }

    fn num(&self, name: &str, position: Option<usize>) -> Option<Num> {
        let (v, refs) = self.get(name, position)?;
        let value = v.num()?;
        Some(Num { value, reference: refs.first().cloned().flatten().map(|r| r.to_string()) })
    }

    fn flag(&self, name: &str, position: Option<usize>) -> bool {
        self.value(name, position).is_some_and(Value::truthy)
    }
}

fn reference(refs: &[Option<Rc<str>>], i: usize) -> Option<String> {
    refs.get(i).cloned().flatten().map(|r| r.to_string())
}

/// Builds the node for built-in `inst`, or `None` when no built-in has its name.
pub fn instantiate(ev: &mut Evaluator, inst: &Instance, env: &Env) -> EResult<Option<CsgNode>> {
    let name = inst.name.as_str();
    let known = matches!(
        name,
        "cube" | "sphere" | "cylinder" | "polyhedron" | "square" | "circle" | "polygon" | "linear_extrude"
            | "rotate_extrude" | "translate" | "rotate" | "scale" | "mirror" | "multmatrix" | "resize" | "color"
            | "render" | "group" | "union" | "difference" | "intersection" | "offset"
            | "surface" | "projection" | "fill"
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
    let args = CallArgs { items };
    // `$` arguments apply to this call and its children.
    let frame = Frame::child(env);
    for (n, v, _) in &args.items {
        if let Some(n) = n.as_ref().filter(|n| n.starts_with('$')) {
            frame.set(n, Binding { value: v.clone(), reference: None });
        }
    }
    let resolution = Resolution {
        fn_: lookup_num(ev, "$fn", &frame),
        fa: lookup_num(ev, "$fa", &frame),
        fs: lookup_num(ev, "$fs", &frame),
    };
    let children = ev.eval_scope(&inst.children, &frame, None)?;
    let kind = match name {
        "cube" => {
            let size = size_num(ev, pos, "cube", &args, 3, false);
            CsgKind::Cube { size: [size[0].clone(), size[1].clone(), size[2].clone()], center: args.flag("center", Some(1)) }
        }
        "sphere" => CsgKind::Sphere { r: radius(&args, "r", "d", Some(0)).unwrap_or(Num::plain(1.0)), resolution },
        "cylinder" => {
            let h = args.num("h", Some(0)).unwrap_or(Num::plain(1.0));
            let r = radius(&args, "r", "d", None);
            let r1 = radius(&args, "r1", "d1", Some(1)).or_else(|| r.clone()).unwrap_or(Num::plain(1.0));
            let r2 = radius(&args, "r2", "d2", Some(2)).or(r).unwrap_or(Num::plain(1.0));
            CsgKind::Cylinder { h, r1, r2, center: args.flag("center", Some(3)), resolution }
        }
        "polyhedron" => {
            let points = points3(args.value("points", Some(0)));
            let faces = index_lists(args.value("faces", Some(1)).or_else(|| args.value("triangles", None)));
            CsgKind::Polyhedron { points, faces }
        }
        "square" => {
            let size = size_num(ev, pos, "square", &args, 2, true);
            CsgKind::Square { size: [size[0].clone(), size[1].clone()], center: args.flag("center", Some(1)) }
        }
        "circle" => CsgKind::Circle { r: radius(&args, "r", "d", Some(0)).unwrap_or(Num::plain(1.0)), resolution },
        "polygon" => {
            let points = points2(args.value("points", Some(0)));
            let paths = args.value("paths", Some(1)).map(|v| index_lists(Some(v)));
            CsgKind::Polygon { points, paths }
        }
        "linear_extrude" => {
            let v = args.value("v", None).and_then(|v| v.numbers()).filter(|v| v.len() == 3);
            // `h` is the manual's alias of `height`.
            let height = args.num("height", Some(0)).or_else(|| args.num("h", None));
            let height = match (&height, &v) {
                (Some(h), _) => h.clone(),
                (None, Some(v)) => Num::plain((v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()),
                (None, None) => Num::plain(100.0),
            };
            let direction = match v {
                Some(v) => {
                    let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                    if len > 0.0 { [v[0] / len, v[1] / len, v[2] / len] } else { [0.0, 0.0, 1.0] }
                }
                None => [0.0, 0.0, 1.0],
            };
            let scale = match args.value("scale", Some(5)) {
                Some(Value::Num(s)) => [*s, *s],
                Some(v) => v.numbers().filter(|s| s.len() == 2).map(|s| [s[0], s[1]]).unwrap_or([1.0, 1.0]),
                None => [1.0, 1.0],
            };
            CsgKind::LinearExtrude {
                height,
                center: args.flag("center", Some(1)),
                twist: args.num("twist", Some(3)).map_or(0.0, |n| n.value),
                scale,
                direction,
                resolution,
            }
        }
        "rotate_extrude" => CsgKind::RotateExtrude { angle: args.num("angle", None).unwrap_or(Num::plain(360.0)), resolution },
        "translate" => {
            let v = vector_num(&args, "v", Some(0), 3, 0.0);
            let m = translation([v[0].value, v[1].value, v[2].value]);
            CsgKind::Transform { op: TransformOp::Translate, matrix: m, params: v }
        }
        "rotate" => rotate(&args),
        "scale" => {
            let v = match args.get("v", Some(0)) {
                Some((Value::Num(s), refs)) => vec![Num { value: *s, reference: reference(refs, 0) }; 3],
                _ => vector_num(&args, "v", Some(0), 3, 1.0),
            };
            let mut m = identity();
            for i in 0..3 {
                m[i][i] = v[i].value;
            }
            CsgKind::Transform { op: TransformOp::Scale, matrix: m, params: v }
        }
        "mirror" => {
            let v = vector_num(&args, "v", Some(0), 3, 0.0);
            let n = [v[0].value, v[1].value, v[2].value];
            let len2 = n[0] * n[0] + n[1] * n[1] + n[2] * n[2];
            let mut m = identity();
            if len2 > 0.0 {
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
            if let Some(Value::Vec(rows)) = args.value("m", Some(0)) {
                for (i, row) in rows.iter().take(4).enumerate() {
                    if let Some(r) = row.numbers() {
                        for (j, x) in r.iter().take(4).enumerate() {
                            m[i][j] = *x;
                        }
                    }
                }
            }
            CsgKind::Transform { op: TransformOp::Multmatrix, matrix: m, params: Vec::new() }
        }
        "resize" => {
            // `newsize` is a vector; a single number sizes nothing.
            let size = match args.value("newsize", Some(0)) {
                Some(Value::Vec(_)) => vector_num(&args, "newsize", Some(0), 3, 0.0),
                _ => vec![Num::plain(0.0); 3],
            };
            let auto = match args.value("auto", Some(1)) {
                Some(Value::Vec(v)) => {
                    let mut a = [false; 3];
                    for (i, x) in v.iter().take(3).enumerate() {
                        a[i] = x.truthy();
                    }
                    a
                }
                Some(v) => [v.truthy(); 3],
                None => [false; 3],
            };
            CsgKind::Resize { size: [size[0].value, size[1].value, size[2].value], auto }
        }
        "color" => {
            let alpha = args.value("alpha", Some(1)).and_then(Value::num);
            let rgba = color(args.value("c", Some(0)), alpha);
            if rgba.is_none() {
                ev.warn(pos, "color() parameter could not be read; no colour applied");
            }
            CsgKind::Color { rgba }
        }
        // `r` rounds and wins over `delta` (a warning); with neither, r = 1.
        "offset" => {
            let r = args.num("r", Some(0)).map(|n| n.value);
            let delta = args.num("delta", None).map(|n| n.value);
            match (r, delta) {
                (Some(r), delta) => {
                    if delta.is_some() {
                        ev.warn(pos, "offset(): \"delta\" is left out, as \"r\" is given too");
                    }
                    CsgKind::Offset { distance: r, corners: OffsetCorners::Round }
                }
                (None, Some(d)) => CsgKind::Offset {
                    distance: d,
                    corners: if args.flag("chamfer", None) { OffsetCorners::Chamfer } else { OffsetCorners::Miter },
                },
                (None, None) => CsgKind::Offset { distance: 1.0, corners: OffsetCorners::Round },
            }
        }
        "projection" => CsgKind::Projection { cut: args.flag("cut", Some(0)) },
        "fill" => CsgKind::Fill,
        "render" => CsgKind::Render,
        "group" => CsgKind::Group,
        "union" => CsgKind::Union,
        "difference" => CsgKind::Difference,
        "intersection" => CsgKind::Intersection,
        "import" if mesh_import(&args).is_some() => {
            let (path, format) = mesh_import(&args).expect("checked");
            let center = args.flag("center", None);
            match ev.load_data(&path, pos) {
                Some((file, data)) => CsgKind::Import { format, file, data, center },
                // Unreadable: a warning, and the import makes nothing.
                None => CsgKind::Group,
            }
        }
        // An import of no file, or of a drawing that cannot be read, makes
        // nothing with a warning, as the reference does. DXF and SVG
        // drawings are read; other drawings are not built yet.
        "import" => match args.value("file", Some(0)) {
            Some(Value::Str(path)) => {
                let path = path.to_string();
                let lower = path.to_ascii_lowercase();
                let text_arg = |name: &str| match args.value(name, None) {
                    Some(Value::Str(l)) => Some(l.to_string()),
                    _ => None,
                };
                match ev.load_data(&path, pos) {
                    Some((file, data)) if lower.ends_with(".dxf") && drawing_args(&args, &["layer", "origin", "scale"]) => {
                        let placement = super::dxf::DrawingPlacement {
                            layer: text_arg("layer"),
                            origin: match args.value("origin", None).and_then(|v| v.numbers()) {
                                Some(o) if o.len() == 2 => [o[0], o[1]],
                                _ => [0.0, 0.0],
                            },
                            scale: args.num("scale", None).map(|n| n.value).unwrap_or(1.0),
                        };
                        let regions = super::dxf::read_dxf(&String::from_utf8_lossy(&data), &placement).map(|(loops, warnings)| {
                            for warning in warnings {
                                ev.warn(pos, format!("import of '{path}': {warning}"));
                            }
                            vec![loops]
                        });
                        CsgKind::Drawing { file, regions, center: args.flag("center", None) }
                    }
                    Some((file, data)) if lower.ends_with(".svg") && drawing_args(&args, &["id", "layer", "dpi"]) => {
                        let placement = super::svg::SvgPlacement {
                            id: text_arg("id"),
                            layer: text_arg("layer"),
                            dpi: args.num("dpi", None).map(|n| n.value).unwrap_or(72.0),
                        };
                        let regions = super::svg::read_svg(&String::from_utf8_lossy(&data), &placement).map(|(regions, warnings)| {
                            for warning in warnings {
                                ev.warn(pos, format!("import of '{path}': {warning}"));
                            }
                            regions
                        });
                        CsgKind::Drawing { file, regions, center: args.flag("center", None) }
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
        "surface" => match args.value("file", Some(0)) {
            Some(Value::Str(path)) => {
                let path = path.to_string();
                match ev.load_data(&path, pos) {
                    Some((file, data)) => match super::surface::read_surface(&data, args.flag("invert", None)) {
                        Ok(heights) => CsgKind::Surface { file, heights: Ok(heights), center: args.flag("center", None) },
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
    };
    Ok(Some(CsgNode { kind, children, origin: ev.provenance(name, pos), highlight: false }))
}

/// The file and format of an `import()` this importer reads: a mesh file
/// (STL, OFF, OBJ, 3MF), given as `file` or first, with at most `convexity`
/// (a display hint) and `center` beside it. Anything else stays unbuilt,
/// refused by name.
fn mesh_import(args: &CallArgs) -> Option<(String, MeshFormat)> {
    let Some(Value::Str(path)) = args.value("file", Some(0)) else { return None };
    let format = MeshFormat::of(path)?;
    let only_known = args.items.iter().enumerate().all(|(i, (n, _, _))| match n.as_deref() {
        None => i == 0,
        Some(n) => n == "file" || n == "convexity" || n == "center" || n.starts_with('$'),
    });
    only_known.then(|| (path.to_string(), format))
}

/// The arguments of a drawing's `import()` read: `file` (or first),
/// `center`, `convexity` (a display hint), `$` variables, and the format's
/// own (`layer`, `origin`, `scale` for DXF; `id`, `layer`, `dpi` for SVG).
fn drawing_args(args: &CallArgs, own: &[&str]) -> bool {
    args.items.iter().enumerate().all(|(i, (n, _, _))| match n.as_deref() {
        None => i == 0,
        Some(n) => ["file", "center", "convexity"].contains(&n) || own.contains(&n) || n.starts_with('$'),
    })
}

fn lookup_num(ev: &Evaluator, name: &str, env: &Env) -> f64 {
    ev.lookup(name, env).and_then(|b| b.value.num()).unwrap_or(0.0)
}

/// `r` or half of `d` (with `d`'s reference only when it is plain: a diameter
/// halved is computed, so it carries none).
fn radius(args: &CallArgs, r: &str, d: &str, position: Option<usize>) -> Option<Num> {
    if let Some(Num { value, .. }) = args.num(d, None) {
        return Some(Num::plain(value / 2.0));
    }
    args.num(r, position)
}

/// A size or vector argument: a number fills every component, a vector gives
/// them in order; anything else is the default.
/// The `size` of `cube` and `square`: a number for every side, or a vector of
/// exactly `n` numbers; a missing size is 1. Anything else warns and keeps the
/// default 1 where it could not be read: the whole size for a vector of the
/// wrong length, and for `square` (`all_or_nothing`) any unreadable side; for
/// `cube` the sides from the first unreadable one on.
fn size_num(ev: &mut Evaluator, pos: Pos, call: &str, args: &CallArgs, n: usize, all_or_nothing: bool) -> Vec<Num> {
    let mut size = vec![Num::plain(1.0); n];
    match args.get("size", Some(0)) {
        None | Some((Value::Undef, _)) => {}
        Some((Value::Num(x), refs)) => size = vec![Num { value: *x, reference: reference(refs, 0) }; n],
        Some((value, refs)) => {
            let items = match value {
                Value::Vec(items) if items.len() == n => items.as_slice(),
                _ => &[],
            };
            let read = items.iter().take_while(|v| v.num().is_some()).count();
            if read == n {
                for (i, v) in items.iter().enumerate() {
                    size[i] = Num { value: v.num().unwrap_or(1.0), reference: reference(refs, i) };
                }
            } else {
                if !all_or_nothing {
                    for (i, v) in items.iter().take(read).enumerate() {
                        size[i] = Num { value: v.num().unwrap_or(1.0), reference: reference(refs, i) };
                    }
                }
                ev.warn(pos, format!("{call}() size could not be read as a number or {n} numbers; an unread side is 1"));
            }
        }
    }
    size
}

fn vector_num(args: &CallArgs, name: &str, position: Option<usize>, n: usize, default: f64) -> Vec<Num> {
    match args.get(name, position) {
        Some((Value::Num(x), refs)) => vec![Num { value: *x, reference: reference(refs, 0) }; n],
        Some((Value::Vec(items), refs)) => (0..n)
            .map(|i| match items.get(i).and_then(Value::num) {
                Some(x) => Num { value: x, reference: reference(refs, i) },
                None => Num::plain(default),
            })
            .collect(),
        _ => vec![Num::plain(default); n],
    }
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
fn rotate(args: &CallArgs) -> CsgKind {
    let a = args.get("a", Some(0));
    let axis = args.value("v", Some(1)).and_then(Value::numbers).filter(|v| v.len() == 3);
    let (matrix, params) = match (a, axis) {
        (Some((Value::Num(deg), refs)), Some(v)) => {
            let len = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
            let m = if len > 0.0 {
                let (x, y, z) = (v[0] / len, v[1] / len, v[2] / len);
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
                m
            } else {
                identity()
            };
            (m, vec![Num { value: *deg, reference: reference(refs, 0) }])
        }
        (Some((Value::Num(deg), refs)), None) => {
            (axis_rotation(2, *deg), vec![Num::plain(0.0), Num::plain(0.0), Num { value: *deg, reference: reference(refs, 0) }])
        }
        (Some((Value::Vec(items), refs)), _) => {
            let angles: Vec<Num> = (0..3)
                .map(|i| Num { value: items.get(i).and_then(Value::num).unwrap_or(0.0), reference: reference(refs, i) })
                .collect();
            let m = multiply(
                &axis_rotation(2, angles[2].value),
                &multiply(&axis_rotation(1, angles[1].value), &axis_rotation(0, angles[0].value)),
            );
            (m, angles)
        }
        _ => (identity(), Vec::new()),
    };
    CsgKind::Transform { op: TransformOp::Rotate, matrix, params }
}

fn points3(v: Option<&Value>) -> Vec<[f64; 3]> {
    let Some(Value::Vec(items)) = v else { return Vec::new() };
    items
        .iter()
        .filter_map(|p| p.numbers())
        .map(|p| [p.first().copied().unwrap_or(0.0), p.get(1).copied().unwrap_or(0.0), p.get(2).copied().unwrap_or(0.0)])
        .collect()
}

fn points2(v: Option<&Value>) -> Vec<[f64; 2]> {
    let Some(Value::Vec(items)) = v else { return Vec::new() };
    items
        .iter()
        .filter_map(|p| p.numbers())
        .map(|p| [p.first().copied().unwrap_or(0.0), p.get(1).copied().unwrap_or(0.0)])
        .collect()
}

fn index_lists(v: Option<&Value>) -> Vec<Vec<usize>> {
    let Some(Value::Vec(items)) = v else { return Vec::new() };
    items
        .iter()
        .filter_map(|f| f.numbers())
        .map(|f| f.iter().filter(|x| **x >= 0.0).map(|x| *x as usize).collect())
        .collect()
}

/// A colour argument: a vector `[r, g, b(, a)]` in 0..1, a name, or `#rgb`,
/// `#rgba`, `#rrggbb`, `#rrggbbaa`; `alpha` overrides the alpha.
fn color(c: Option<&Value>, alpha: Option<f64>) -> Option<[f64; 4]> {
    let mut rgba = match c? {
        Value::Vec(v) => {
            let n = v.iter().map(Value::num).collect::<Option<Vec<f64>>>()?;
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
