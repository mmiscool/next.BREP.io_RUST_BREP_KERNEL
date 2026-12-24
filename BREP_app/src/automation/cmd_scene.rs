//! Scene queries and selection: what exists, what is under a point, what is
//! selected, mass properties. Points are egui surface points; the viewport
//! offset is applied here.
use crate::automation::command::{app_command, read_engine, parse_args, schema_of, CommandSpec, Ctx, NoArgs, Outcome};
use crate::automation::cmd_document::parse;
use crate::panels::weld_exchange::{self, ImportedWelds, PacketExport, WeldPacket};
use brep_render::engine_state::SpotPointSet;
use serde::Deserialize;
use serde_json::{json, Value};

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PointArgs {
    pub x: f32,
    pub y: f32,
}

/// The Draft Analysis view: on or off, and what it reads with. Every field
/// is optional; an absent one leaves that setting as it is.
#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct DraftAnalysisArgs {
    /// `true` turns the view on, `false` off. Setting any other field turns it on.
    #[serde(default)]
    pub open: Option<bool>,
    /// The pull reference: a flat face (its outward normal), a datum plane or
    /// a straight edge. `""` clears it (the last Draft feature's pull, else +Z).
    #[serde(default)]
    pub pull_direction: Option<String>,
    #[serde(default)]
    pub flip_pull: Option<bool>,
    /// The minimum draft, degrees, at least 0 and under 90.
    #[serde(default)]
    pub min_angle: Option<f64>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SelectArgs {
    /// `solid` | `face` | `edge` | `datum`
    pub kind: String,
    pub name: String,
}

/// The whole selection at once — the shape `selection` returns, minus the
/// position-keyed vertices.
#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SelectionSetArgs {
    #[serde(default)]
    pub solids: Vec<String>,
    #[serde(default)]
    pub faces: Vec<String>,
    #[serde(default)]
    pub edges: Vec<String>,
    #[serde(default)]
    pub datums: Vec<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VisibleArgs {
    pub name: String,
    pub visible: bool,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MassArgs {
    /// Include internal resistance nuggets in the whole-model sum.
    #[serde(default)]
    pub gross: bool,
    /// A solid name; omitted = every resident solid.
    #[serde(default)]
    pub name: Option<String>,
    #[serde(default = "one")]
    pub density: f64,
}
fn one() -> f64 {
    1.0
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VolumeArgs {
    /// Include internal resistance nuggets in the whole-model sum.
    #[serde(default)]
    pub gross: bool,
    /// A solid name; omitted = every resident solid (summed).
    #[serde(default)]
    pub name: Option<String>,
}

/// Surface point → viewport-local point (what the engine's pickers take).
fn local(ctx: &Ctx<'_>, x: f32, y: f32) -> Result<(f64, f64), String> {
    let r = ctx.app.viewport.last_rect().ok_or("the 3D viewport was not drawn last frame")?;
    Ok(((x - r.min.x) as f64, (y - r.min.y) as f64))
}

// These schemas describe the existing JSON producers in scene_query.rs and
// Scene::listing_json. Keep their wire shapes: summary bounds are xyz objects,
// per-solid bounds are arrays, and aggregate mass tensors are explicitly null.
fn number3_schema() -> Value {
    json!({"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3})
}

fn scene_entities_result_schema() -> Value {
    let names = json!({"type":"array","items":{"type":"string"}});
    let count = json!({"type":"integer","minimum":0});
    json!({
        "type":"object",
        "properties":{
            "solids":{"type":"array","items":{
                "type":"object",
                "properties":{
                    "name":{"type":"string"},"visible":{"type":"boolean"},
                    "faces":names,"edges":names,
                    "vertices":{"type":"array","items":{
                        "type":"object",
                        "properties":{"topoId":count,"position":number3_schema()},
                        "required":["topoId","position"],"additionalProperties":false
                    }}
                },
                "required":["name","visible","faces","edges","vertices"],"additionalProperties":false
            }},
            "listing":{"type":"array","items":{
                "type":"object",
                "properties":{"name":{"type":"string"},"kind":{"const":"SOLID"},
                    "visible":{"type":"boolean"},"faces":count,"edges":count,"vertices":count},
                "required":["name","kind","visible","faces","edges","vertices"],"additionalProperties":false
            }}
        },
        "required":["solids","listing"],"additionalProperties":false
    })
}

fn model_inspect_result_schema() -> Value {
    let xyz = json!({"type":"object",
        "properties":{"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}},
        "required":["x","y","z"],"additionalProperties":false});
    let nullable_number = json!({"type":["number","null"]});
    json!({
        "type":"object",
        "properties":{
            "solidCount":{"type":"integer","minimum":0},"valid":{"type":"boolean"},
            "volumeMm3":nullable_number,
            "boundsMm":{"type":["object","null"],"properties":{"min":xyz,"max":xyz},
                "required":["min","max"],"additionalProperties":false},
            "warnings":{"type":"array","items":{"type":"string"}},
            "solids":{"type":"array","items":{
                "type":"object",
                "properties":{
                    "name":{"type":"string"},"valid":{"type":"boolean"},"volumeMm3":nullable_number,
                    "boundsMm":{"type":"object","properties":{"min":number3_schema(),"max":number3_schema()},
                        "required":["min","max"],"additionalProperties":false},
                    "issues":{"type":"array","items":{"type":"object",
                        "properties":{"severity":{"type":"string"},"message":{"type":"string"}},
                        "required":["severity","message"],"additionalProperties":false}}
                },
                "required":["name","valid","volumeMm3","boundsMm","issues"],"additionalProperties":false
            }}
        },
        "required":["solidCount","valid","volumeMm3","boundsMm","warnings","solids"],"additionalProperties":false
    })
}

fn mass_properties_result_schema() -> Value {
    let matrix = json!({"type":"array","items":number3_schema(),"minItems":3,"maxItems":3});
    // Finite density can still overflow scaled values; serde_json emits null
    // for those non-finite results. Preserve that existing wire behavior.
    let scaled3 = json!({"type":"array","items":{"type":["number","null"]},"minItems":3,"maxItems":3});
    let scaled_matrix = json!({"type":"array","items":scaled3,"minItems":3,"maxItems":3});
    // The app converts producer ok=false replies into tool errors, so only the
    // successful single-solid and aggregate shapes belong in outputSchema.
    let mut properties = json!({
        "ok":{"const":true},"target":{"type":"string"},
        "density":{"type":"number"},"volume":{"type":"number"},
        "surfaceArea":{"type":"number"},"mass":{"type":["number","null"]},"centroid":number3_schema()
    });
    let required = json!(["ok","target","solidCount","density","volume","surfaceArea","mass",
        "centroid","inertia","principalMoments","principalAxes"]);
    properties["solidCount"] = json!({"const":1});
    properties["inertia"] = scaled_matrix;
    properties["principalMoments"] = scaled3;
    properties["principalAxes"] = matrix;
    let single = json!({"type":"object","properties":properties,"required":required,"additionalProperties":false});
    properties["solidCount"] = json!({"type":"integer","minimum":2});
    for field in ["inertia", "principalMoments", "principalAxes"] {
        properties[field] = json!({"type":"null"});
    }
    let aggregate = json!({"type":"object","properties":properties,"required":required,"additionalProperties":false});
    json!({"type":"object","oneOf":[single,aggregate]})
}

fn scene_entities(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let engine = ctx.app.docs.engine();
    Ok(Outcome::Done(json!({
        "solids": parse(&engine.scene_entities_json()),
        "listing": parse(&engine.scene_listing_json()),
    })))
}

// Raw geometric hits and selection-filtered candidates have different wire
// shapes (pick::candidates_to_json versus selection_ux::candidates_at).
fn pick_candidate_schema() -> Value {
    json!({"type":"object","properties":{
        "kind":{"type":"string","enum":["VERTEX","EDGE","FACE","PLANE","SOLID","COMPONENT"]},
        "name":{"type":"string"},"solid":{"type":"string"},
        "depth":{"type":"number"},"screenDist":{"type":"number"},"position":number3_schema()
    },"required":["kind","name","solid","depth","screenDist","position"],"additionalProperties":false})
}
fn pick_result_schema() -> Value {
    json!({"type":"object","properties":{"candidates":{"type":"array","items":pick_candidate_schema()}},
        "required":["candidates"],"additionalProperties":false})
}
fn hover_result_schema() -> Value {
    json!({"type":"object","properties":{"changed":{"type":"boolean"},
        "candidate":{"anyOf":[pick_candidate_schema(),{"type":"null"}]}},
        "required":["changed","candidate"],"additionalProperties":false})
}
fn locate_result_schema() -> Value {
    // Filtered kind labels also describe application-specific entities (e.g.
    // sketches); do not restrict them to the raw geometric PickKind enum.
    let candidate = json!({"type":"object","properties":{
        "kind":{"type":"string"},"name":{"type":"string"},"solid":{"type":"string"},"depth":{"type":"number"}
    },"required":["kind","name","solid","depth"],"additionalProperties":false});
    let nullable_candidate = json!({"anyOf":[candidate,{"type":"null"}]});
    json!({"type":"object","properties":{
        "kind":{"type":"string"},"name":{"type":"string"},"owner":{"type":"string"},
        "x":{"type":"number"},"y":{"type":"number"},"depth":{"type":"number"},
        "visible":{"type":"boolean"},"world":number3_schema(),
        "under":{"type":"array","items":candidate},"rank":{"type":["integer","null"],"minimum":0},
        "takes":nullable_candidate,"reaches":{"type":"boolean"},"occluded_by":nullable_candidate
    },"required":["kind","name","owner","x","y","depth","visible","world","under","rank","takes","reaches","occluded_by"],"additionalProperties":false})
}

fn pick(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: PointArgs = parse_args(args)?;
    let (lx, ly) = local(ctx, a.x, a.y)?;
    Ok(Outcome::Done(json!({ "candidates": parse(&ctx.app.docs.engine().pick_json(lx, ly)) })))
}

fn draft_analysis(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: DraftAnalysisArgs = parse_args(args)?;
    let engine = ctx.app.docs.engine_mut();
    let settings = a.pull_direction.is_some() || a.flip_pull.is_some() || a.min_angle.is_some();
    if a.open == Some(false) {
        if settings {
            return Err("open: false turns the view off; send the settings without it".into());
        }
        engine.draft_analysis_close();
    } else if settings {
        let pull = a.pull_direction.map(|name| Some(name).filter(|n| !n.trim().is_empty()));
        engine.draft_analysis_set(pull, a.flip_pull, a.min_angle)?;
    } else if a.open == Some(true) {
        engine.draft_analysis_open();
    }
    Ok(Outcome::Done(engine.draft_analysis_json()))
}

fn draft_analysis_result_schema() -> Value {
    let number = json!({"type":"number"});
    let face = json!({"type":"object","properties":{
        "solid":{"type":"string"},"face":{"type":"string"},"minDeg":number,"maxDeg":number,
        "class":{"enum":["positive","negative","needsDraft","straddle","cap"]},
        "curved":{"type":"boolean"},"nearLimit":{"type":"boolean"}
    },"required":["solid","face","minDeg","maxDeg","class","curved","nearLimit"],"additionalProperties":false});
    let count = json!({"type":"integer","minimum":0});
    json!({"type":"object","properties":{
        "open":{"type":"boolean"},
        "pullDirection":{"type":["string","null"]},
        "flipPull":{"type":"boolean"},
        "minAngle":number,
        "pull":{"type":"array","items":number,"minItems":3,"maxItems":3},
        "pullSource":{"type":"string"},
        "error":{"type":["string","null"]},
        "counts":{"type":"object","properties":{"positive":count,"negative":count,"needsDraft":count,"straddle":count,"cap":count},
            "required":["positive","negative","needsDraft","straddle","cap"],"additionalProperties":false},
        "faces":{"type":"array","items":face}
    },"required":["open"],"additionalProperties":false})
}

fn hover(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: PointArgs = parse_args(args)?;
    let (lx, ly) = local(ctx, a.x, a.y)?;
    let changed = ctx.app.docs.engine_mut().hover_at(lx, ly);
    Ok(Outcome::Done(json!({ "changed": changed, "candidate": parse(&ctx.app.docs.engine().hover_json(lx, ly)) })))
}

// One producer for select/selection_set/selection: EngineState::selection_json
// (BREP_render/src/engine_state/selection_ux.rs). Vertices are a count because
// they are position-keyed, unlike the named entities in the four arrays.
fn selection_result_schema() -> Value {
    let names = json!({"type":"array","items":{"type":"string"}});
    let selection = json!({
        "type":"object",
        "properties":{"solids":names,"faces":names,"edges":names,"datums":names,"vertices":{"type":"integer","minimum":0}},
        "required":["solids","faces","edges","datums","vertices"],
        "additionalProperties":false
    });
    json!({"type":"object","properties":{"selection":selection},"required":["selection"],"additionalProperties":false})
}

fn selection_clear_result_schema() -> Value {
    json!({"type":"object","properties":{"changed":{"type":"boolean"}},"required":["changed"],"additionalProperties":false})
}

fn select(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: SelectArgs = parse_args(args)?;
    let ok = ctx.app.docs.engine_mut().select_by_name(&a.kind, &a.name);
    if !ok {
        return Err(format!("nothing selected: unknown kind `{}` or name `{}`", a.kind, a.name));
    }
    Ok(Outcome::Done(json!({ "selection": ctx.app.docs.engine().selection_value() })))
}

fn selection_set(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: SelectionSetArgs = parse_args(args)?;
    ctx.app
        .docs
        .engine_mut()
        .set_selection(&a.solids, &a.faces, &a.edges, &a.datums);
    Ok(Outcome::Done(json!({ "selection": ctx.app.docs.engine().selection_value() })))
}

fn select_clear(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let changed = ctx.app.docs.engine_mut().clear_selection();
    Ok(Outcome::Done(json!({ "changed": changed })))
}

/// THE delete-selection command (`crate::delete_selection`): what the Delete
/// key and the context bar's Delete entries run.
fn selection_delete(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    match crate::delete_selection::delete_selection(&mut ctx.app.docs)? {
        Some(target) => Ok(Outcome::Done(json!({ "deleted": true, "kind": target.kind(), "id": target.id() }))),
        None => Ok(Outcome::Done(json!({ "deleted": false, "kind": null, "id": null }))),
    }
}

fn selection_delete_result_schema() -> Value {
    json!({"type":"object","properties":{
        "deleted":{"type":"boolean"},
        "kind":{"type":["string","null"],"enum":["sketch","sketch3d","ecad","sheetObject","pmiAnnotation","constraint","component","feature",null]},
        "id":{"type":["string","null"]}
    },"required":["deleted","kind","id"],"additionalProperties":false})
}

fn selection(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    read_engine(ctx, args, |e| json!({ "selection": e.selection_value() }))
}

fn set_visible(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: VisibleArgs = parse_args(args)?;
    let ok = ctx.app.docs.engine_mut().set_visible(&a.name, a.visible);
    if !ok {
        return Err(format!("no scene entity `{}`", a.name));
    }
    Ok(Outcome::Done(json!({}))) 
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LocateArgs {
    /// `solid` | `face` | `edge` | `vertex`
    pub kind: String,
    /// The entity name (a vertex takes its topoId as a number string).
    pub name: String,
}

/// The ARC-LENGTH midpoint of a display polyline — half the accumulated chord
/// length in from either end, interpolated inside the segment that straddles it.
///
/// Not `pl[pl.len() / 2]`, which this used to be. A display polyline is sampled
/// to a chord tolerance, so a STRAIGHT edge carries exactly two points and the
/// index midpoint of two points is `pl[1]`: an ENDPOINT. Every straight edge of
/// a box therefore anchored on a corner, three edges answered with the same
/// point, and `click_entity` on any of them reported the vertex — or another
/// edge — in the way. Arc length also beats the index midpoint on a sampled
/// curve, where the samples are denser through the bends.
///
/// `None` only for an empty polyline. A zero-length one answers with its first
/// point.
fn polyline_midpoint(polyline: &[[f32; 3]]) -> Option<[f64; 3]> {
    let point = |i: usize| -> [f64; 3] {
        let p = polyline[i];
        [p[0] as f64, p[1] as f64, p[2] as f64]
    };
    if polyline.is_empty() {
        return None;
    }
    let seg = |i: usize| -> f64 {
        let (a, b) = (point(i), point(i + 1));
        ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt()
    };
    let total: f64 = (0..polyline.len().saturating_sub(1)).map(seg).sum();
    if total <= 0.0 {
        return Some(point(0));
    }
    let mut walked = 0.0;
    for i in 0..polyline.len() - 1 {
        let len = seg(i);
        if walked + len >= total / 2.0 {
            let t = if len > 0.0 { (total / 2.0 - walked) / len } else { 0.0 };
            let (a, b) = (point(i), point(i + 1));
            return Some([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]);
        }
        walked += len;
    }
    Some(point(polyline.len() - 1))
}

/// The world point that stands for an entity: a face's display-triangle
/// centroid, an edge's arc-length midpoint, a vertex's position, a solid's
/// bounding-box centre.
///
/// A committed SKETCH is a scene solid too (`SolidDisplay::is_sketch`), and it
/// is the one display that may carry NO MESH: an open chain draws only its
/// segments, a hole-placement sketch only its points, and a Helix draws one
/// edge. Those are exactly the things a Revolve axis, a Sweep path, a Tube path
/// and a Hole placement are picked from, and `kind: "solid"` used to refuse
/// every one of them with "has no display mesh". So a mesh-less display falls
/// back to a point that is ON its geometry — the midpoint of its longest edge,
/// else its first vertex — rather than to a bounding-box centre, which for an
/// open chain need not lie on the chain at all.
fn anchor_point(scene: &brep_render::scene::RenderScene, kind: &str, name: &str) -> Result<([f64; 3], String), String> {
    match kind {
        "solid" => {
            let solid = scene.solid(name).ok_or_else(|| format!("no solid `{name}`"))?;
            let pos = &solid.mesh.positions;
            if pos.is_empty() {
                // See the note above: a mesh-less sketch sheet anchors ON its
                // own geometry, not at the centre of a box around it.
                let longest = solid
                    .edges
                    .iter()
                    .filter(|e| e.polyline.len() >= 2)
                    .max_by(|a, b| {
                        let span = |e: &brep_render::scene::EdgeDisplay| {
                            e.polyline.windows(2).map(|w| {
                                let (p, q) = (w[0], w[1]);
                                (((q[0] - p[0]) as f64).powi(2) + ((q[1] - p[1]) as f64).powi(2) + ((q[2] - p[2]) as f64).powi(2)).sqrt()
                            }).sum::<f64>()
                        };
                        span(a).total_cmp(&span(b))
                    });
                if let Some(point) = longest.and_then(|e| polyline_midpoint(&e.polyline)) {
                    return Ok((point, solid.name.clone()));
                }
                if let Some(vertex) = solid.vertices.first() {
                    return Ok((vertex.position, solid.name.clone()));
                }
                return Err(format!("solid `{name}` has no display mesh, no edge and no vertex to stand for it"));
            }
            let mut lo = [f64::MAX; 3];
            let mut hi = [f64::MIN; 3];
            for p in pos {
                for i in 0..3 {
                    lo[i] = lo[i].min(p[i] as f64);
                    hi[i] = hi[i].max(p[i] as f64);
                }
            }
            Ok(([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, (lo[2] + hi[2]) / 2.0], name.to_string()))
        }
        "face" => {
            for solid in scene.solids() {
                if let Some(face) = solid.faces.iter().find(|f| f.name == name) {
                    let idx = &solid.mesh.indices;
                    let pos = &solid.mesh.positions;
                    let start = (face.tri_start as usize) * 3;
                    let end = ((face.tri_start + face.tri_count) as usize * 3).min(idx.len());
                    if end <= start {
                        return Err(format!("face `{name}` has no triangles"));
                    }
                    let mut acc = [0.0f64; 3];
                    let mut n = 0.0;
                    for &i in &idx[start..end] {
                        if let Some(p) = pos.get(i as usize) {
                            for k in 0..3 {
                                acc[k] += p[k] as f64;
                            }
                            n += 1.0;
                        }
                    }
                    return Ok(([acc[0] / n, acc[1] / n, acc[2] / n], solid.name.clone()));
                }
            }
            Err(format!("no face `{name}`"))
        }
        "edge" => {
            for solid in scene.solids() {
                if let Some(edge) = solid.edges.iter().find(|e| e.name == name) {
                    let point = polyline_midpoint(&edge.polyline)
                        .ok_or_else(|| format!("edge `{name}` has no polyline"))?;
                    return Ok((point, solid.name.clone()));
                }
            }
            Err(format!("no edge `{name}`"))
        }
        "vertex" => {
            let id: u64 = name.parse().map_err(|_| format!("vertex name must be a topoId number, got `{name}`"))?;
            for solid in scene.solids() {
                if let Some(v) = solid.vertices.iter().find(|v| v.topo_id == id) {
                    return Ok((v.position, solid.name.clone()));
                }
            }
            Err(format!("no vertex with topoId {id}"))
        }
        other => Err(format!("kind `{other}` must be solid | face | edge | vertex")),
    }
}

/// Is this pick candidate the ENTITY that was located?
///
/// The candidate's `name` alone cannot answer it. A solid's anchor is its bbox
/// centre, where what the pointer meets is one of its OWN faces; a vertex
/// candidate carries no name at all, only its owning solid. Comparing `name`
/// for every kind — which this used to do — reported a solid and a vertex as
/// covered by themselves, exactly the two kinds a caller most wants to click.
fn candidate_is(candidate: &Value, kind: &str, name: &str, owner: &str) -> bool {
    let field = |k: &str, want: &str| candidate.get(k).and_then(Value::as_str) == Some(want);
    // The OWNING SOLID standing in for one of its parts. The selection filter
    // decides what a click may resolve to, so a reference field that takes
    // SOLIDs offers only solids under the pointer: pressing on a cylinder's top
    // face there picks the cylinder, and that is the click landing on the face,
    // not a click going somewhere else.
    let owning_solid = field("kind", "SOLID") && (field("name", owner) || field("solid", owner));
    match kind {
        // Any face, edge or vertex OF that solid reaches the solid.
        "solid" => field("name", name) || field("solid", name),
        // Vertex candidates are nameless: the owning solid plus the kind is all
        // there is, and `VERTEX_PICK_PX` already bounds how far the pick may be
        // from the anchor.
        "vertex" => (field("kind", "VERTEX") && field("solid", owner)) || owning_solid,
        _ => field("name", name) || owning_solid,
    }
}

fn locate(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: LocateArgs = parse_args(args)?;
    let view = ctx.app.viewport.last_rect().ok_or("the 3D viewport was not drawn last frame")?;
    let engine = ctx.app.viewport_engine();
    let (world, owner) = anchor_point(&engine.scene, &a.kind, &a.name)?;
    let projected = engine.world_to_screen_json(&json!([world]).to_string())?;
    let pts: Vec<[f64; 4]> = serde_json::from_str(&projected).map_err(|e| format!("projection parse: {e}"))?;
    let p = pts.first().ok_or("projection returned nothing")?;
    let (x, y) = (view.min.x as f64 + p[0], view.min.y as f64 + p[1]);
    let visible = p[3] > 0.5;
    // What a click at (x, y) would actually CONSIDER: the ranked, SELECTION-
    // FILTER-respecting candidate list the viewport's own click path builds —
    // construction planes included, filtered-off kinds excluded. The raw scene
    // pick would answer a different question: it reports an edge the live
    // filter forbids, and no plane at all.
    let under: Value = parse(&engine.candidates_at(p[0], p[1]));
    let list = under.as_array().cloned().unwrap_or_default();
    // Where this entity sits in that list. Rank 0 is what a click there
    // resolves to; anything else is something in front of it (and a reference
    // field's picker takes the top candidate outright — there is no pick-list
    // popup in that mode to choose from). `null` means it is not under the
    // pointer at all.
    let rank = list.iter().position(|c| candidate_is(c, &a.kind, &a.name, &owner));
    // …and what a REGULAR click there actually TAKES, which since the selection
    // UX changed is a different question from "the top row of that list". A
    // plain click resolves to the NEAREST admitted candidate by depth
    // (`nearest_candidate_at`); the list's own category-major order — an
    // occluded edge ahead of the face in front of it — is what a dwell, or an
    // Alt+click, opens. In REFERENCE-SELECTION mode none of that applies: the
    // field's picker still takes the top candidate outright, unchanged, so the
    // list's head is the honest answer there.
    let top = list.first().cloned().unwrap_or(Value::Null);
    let takes = if engine.ref_select_active() {
        top.clone()
    } else {
        parse(&engine.nearest_candidate_json(p[0], p[1]))
    };
    // Whether a click at this point REACHES the entity that was named. This, not
    // `rank`, is what `click_entity` refuses on: a click that would land on
    // something else is an error rather than a silent wrong pick.
    let reaches = takes
        .as_object()
        .is_some_and(|_| candidate_is(&takes, &a.kind, &a.name, &owner));
    Ok(Outcome::Done(json!({
        "kind": a.kind,
        "name": a.name,
        "x": x,
        "y": y,
        "depth": p[2],
        "visible": visible,
        "world": world,
        "owner": owner,
        "under": under,
        "rank": rank,
        "takes": takes.clone(),
        "reaches": reaches,
        "occluded_by": if reaches { Value::Null } else { takes },
    })))
}

fn model_inspect(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    // The checks are runner queries: answered now if they are cached, else on
    // the frame the replies land (the frame thread never replays the history).
    if let Some(summary) = ctx.app.docs.engine_mut().model_inspect_poll() {
        return Ok(Outcome::Done(summary));
    }
    let handle = ctx.app.docs.active().handle().to_string();
    Ok(Outcome::Poll(Box::new(move |ctx: &mut Ctx<'_>| {
        let Some(engine) = ctx.app.docs.engine_of_handle_mut(&handle) else {
            return Some(Err("document_unknown: the document closed while it was being inspected".into()));
        };
        engine.model_inspect_poll().map(|summary| Ok(Outcome::Done(summary)))
    })))
}

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct IssueMembers {
    /// Create or reconcile overview and piece sheets with this issue.
    pub sheets:Option<bool>,
    /// Give each of these member IDs its own piece number.
    pub separate:Option<Vec<String>>,
    /// Remove a separation only when stock and finish match again.
    pub reuse:Option<Vec<String>>,
}

fn issue_members(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    let a:IssueMembers=parse_args(args)?;
    ctx.app.docs.engine_mut().issue_members(a.sheets.unwrap_or(false),
        &a.separate.unwrap_or_default(),&a.reuse.unwrap_or_default()).map(Outcome::Done)
}

fn issue_schema() -> Value {
    let mut piece=cut_list_result_schema()["properties"]["cuts"]["items"].take();
    let fields=piece["properties"].as_object_mut().unwrap();
    fields.remove("item");
    fields.remove("massKg");
    for key in ["piece","blank","cope"] { fields.insert(key.into(),json!({"type":"string"})); }
    fields.insert("separate".into(),json!({"type":"boolean"}));
    let required=fields.keys().cloned().collect::<Vec<_>>();
    piece["required"]=json!(required);
    json!({"type":"object","additionalProperties":false,"required":["pieces","sheets","csv"],"properties":{
        "pieces":{"type":"array","items":piece},"sheets":{"type":"array","items":{"type":"string"}},"csv":{"type":"string"}
    }})
}

fn cut_list(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    Ok(Outcome::Done(ctx.app.docs.engine().cut_list()))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct SaveStockPlan {
    /// Revision from scene.stock_plan before the inventory was edited.
    issue_revision: u64,
    #[schemars(schema_with = "stock_input_schema")]
    input: brep_render::engine_state::stock_plan::StockInput,
}

fn stock_input_schema(_: &mut schemars::SchemaGenerator) -> schemars::Schema {
    stock_input().try_into().expect("stock input schema is an object")
}

fn stock_input() -> Value {
    use super::schema_dsl::{array, closed_object_all};
    let length = json!({"type":"number","minimum":0,"maximum":1e9});
    let entry = closed_object_all(json!({
        "name":{"type":"string"},"group":{"type":"string"},"kind":{"enum":["bar","remnant"]},
        "lengthMm":{"type":"number","exclusiveMinimum":0,"maximum":1e9},
        "quantity":{"type":"integer","minimum":0,"maximum":u32::MAX}
    }));
    let mut entries = array(entry);
    entries["maxItems"] = json!(256);
    closed_object_all(json!({"entries":entries,"kerfMm":length,"endTrimMm":length,"minRemnantMm":length}))
}

fn stock_plan_schema() -> Value {
    use super::schema_dsl::{array, closed_object_all, vector};
    let text = json!({"type":"string"});
    let number = json!({"type":"number"});
    let group = closed_object_all(json!({"key":text,"profile":text,"material":text}));
    let cut = closed_object_all(json!({
        "group":group,"blank":text,"piece":text,"member":text,"longPointMm":number,"consumedMm":number,
        "angleDeg":vector(2),"clockDeg":vector(2),"kerfAxialMm":vector(2)
    }));
    let bar = closed_object_all(json!({
        "entry":text,"number":{"type":"integer","minimum":1},"kind":{"enum":["bar","remnant"]},
        "group":group,"lengthMm":number,"remnantMm":number,"wasteMm":number,"cuts":array(cut.clone())
    }));
    let shortage = closed_object_all(json!({"cut":cut,"reason":text}));
    let mut plan = closed_object_all(json!({
        "version":{"const":1},"issueRevision":{"type":"integer","minimum":1},"input":stock_input(),
        "usedBars":array(bar),"shortages":array(shortage),"excluded":array(text),
        "wastePercent":{"type":["number","null"]}
    }));
    plan["type"] = json!(["object","null"]);
    closed_object_all(json!({
        "issueRevision":{"type":["integer","null"],"minimum":1},
        "issueStatus":{"enum":["UNISSUED","REISSUE","STALE","CURRENT"]},
        "planStatus":{"enum":["UNPLANNED","STALE","CURRENT"]},"groups":array(group),"plan":plan
    }))
}

fn stock_plan(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    Ok(Outcome::Done(json!(ctx.app.docs.engine().stock_plan()?)))
}

fn stock_plan_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: SaveStockPlan = parse_args(args)?;
    let report = ctx.app.docs.engine_mut().save_stock_plan(args.issue_revision, args.input)?;
    Ok(Outcome::Done(json!(report)))
}

fn bend_schedule(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    Ok(Outcome::Done(json!({"bends": ctx.app.docs.engine().member_bends()})))
}

fn bend_schedule_schema() -> Value {
    use super::schema_dsl::{array, closed_object_all, closed_object_optional, vector};
    let number = json!({"type":"number"});
    let text = json!({"type":"string"});
    let stations = closed_object_all(json!({
        "bendNumber":{"type":"integer","minimum":1},
        "startMm":number,"endMm":number,"totalLengthMm":number
    }));
    let end_trim = closed_object_all(json!({
        "finishedLengthMm":{"type":"number","exclusiveMinimum":0},
        "startOffsetMm":{"type":"number","minimum":0},
        "endOffsetMm":{"type":"number","minimum":0}
    }));
    let stock_plan = closed_object_all(json!({
        "allowanceMm":{"type":"number","minimum":0},
        "plannedBlankLengthMm":{"type":"number","exclusiveMinimum":0},
        "finishedLengthMm":{"type":"number","exclusiveMinimum":0}
    }));
    let properties = json!({
        "id":text, "path":text, "wallMm":number, "radiusMm":number,
        "angleDeg":number, "centerlineLengthMm":number, "volumeMm3":number,
        "startMm":vector(3), "endMm":vector(3), "centerMm":vector(3), "axis":vector(3),
        "stations":stations, "endTrim":end_trim, "stockPlan":stock_plan
    });
    let mut round = properties.clone();
    round["diameterMm"] = number.clone();
    let mut rectangular = properties.clone();
    rectangular["widthMm"] = number.clone();
    rectangular["heightMm"] = number.clone();
    rectangular["rollDeg"] = number.clone();
    let mut company = properties;
    let company_fields = company.as_object_mut().unwrap();
    company_fields.remove("wallMm");
    company["companySection"] = closed_object_all(json!({
        "code":text, "revision":text, "insertion":text, "rollDeg":number
    }));
    company["companyFrame"] = closed_object_all(json!({
        "rule":{"const":"ROTATION_MINIMIZING","type":"string",
            "description":"Apply the authored roll at path entry. Carry the frame unchanged along straight spans and rotate it with each arc about its bend axis."},
        "planeChangeDeg":{"type":"number","minimum":0,"maximum":90,
            "description":"Smaller angle between this and the previous bend plane, ignoring the directions of their normals. The first bend reports zero."},
        "entryU":vector(3),
        "entryV":vector(3)
    }));
    let rows = json!({"oneOf":[
        closed_object_optional(round, &["stations", "endTrim", "stockPlan"]),
        closed_object_optional(rectangular, &["stations", "endTrim", "stockPlan"]),
        closed_object_optional(company, &["stations", "endTrim", "stockPlan", "companyFrame"])
    ]});
    closed_object_all(json!({"bends": array(rows)}))
}

fn cut_list_result_schema() -> Value {
    let row = json!({"type":"object","properties":{
        "item":{"type":"integer"},"profile":{"type":"string"},"material":{"type":"string"},
        "lengthMm":{"type":"number"},"angle1":{"type":"number"},"angle2":{"type":"number"},
        "clock1":{"type":"number"},"clock2":{"type":"number"},
        "quantity":{"type":"integer"},"massKg":{"type":["number","null"]},
        "members":{"type":"array","items":{"type":"string"}}},
        "required":["item","profile","material","lengthMm","angle1","angle2","clock1","clock2","quantity","massKg","members"],
        "additionalProperties":false});
    json!({"type":"object","properties":{"cuts":{"type":"array","items":row},"csv":{"type":"string"}},
        "required":["cuts","csv"],"additionalProperties":false})
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct WeldmentArgs {
    pub view: ProcessView,
    /// Omit to keep the boundary, or pass an empty string to clear it.
    pub machining_start: Option<String>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ProcessView { Prepared, AsWelded, AsMachined }

fn weldment_state(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    use brep_render::brep_kernel::feature_pipeline::weldment::View;
    let a: WeldmentArgs = parse_args(args)?;
    let engine = ctx.app.docs.engine_mut();
    let mut state = engine.weldment_state();
    state.view = match a.view {
        ProcessView::Prepared => View::Prepared,
        ProcessView::AsWelded => View::AsWelded,
        ProcessView::AsMachined => View::AsMachined,
    };
    if let Some(id) = a.machining_start {
        state.machining_start = (!id.is_empty()).then_some(id);
    }
    engine.set_weldment_state(state.clone())?;
    Ok(Outcome::Done(json!(state)))
}

fn weldment_schema() -> Value {
    json!({"type":"object","additionalProperties":false,"required":["view"],
        "properties":{"view":{"type":"string","enum":["PREPARED","AS_WELDED","AS_MACHINED"]},
                      "machiningStart":{"type":"string"}}})
}

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct JointReview {
    pub edges:Option<Vec<String>>,
    pub members:Option<Vec<String>>,
}

fn joint_review(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    let a:JointReview=parse_args(args)?;
    ctx.app.docs.engine().joint_candidates(&a.edges.unwrap_or_default(),&a.members.unwrap_or_default()).map(Outcome::Done)
}
fn review_schema() -> Value {
    json!({"type":"object","additionalProperties":false,"required":["candidates"],"properties":{
        "candidates":{"type":"array","items":{"type":"object","additionalProperties":false,
            "required":["edge","member","supports","coveredBy","ambiguous"],"properties":{
                "edge":{"type":"string"},"member":{"type":"string"},"ambiguous":{"type":"boolean"},
                "supports":{"type":"array","items":{"type":"string"}},"coveredBy":{"type":["string","null"]}
            }}}}})
}

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct JointBatch {
    pub edges:Vec<String>,
    pub leg_size:f64,
    pub leg_size2:Option<f64>,
}
fn joint_batch(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    let a:JointBatch=parse_args(args)?;
    ctx.app.docs.engine_mut().fit_selected_seams(&a.edges,a.leg_size,a.leg_size2).map(Outcome::Done)
}
fn batch_schema() -> Value {
    json!({"type":"object","additionalProperties":false,"required":["ids"],"properties":{
        "ids":{"type":"array","items":{"type":"string"}}}})
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct WeldFacesArgs {
    /// Resident joint face names, in leg order.
    faces: Option<Vec<String>>,
    /// Resident solids or assembly components to search for mating faces.
    members: Option<Vec<String>>,
    leg_size: f64,
    leg_size2: Option<f64>,
    /// Neighbour search distance in mm. Defaults to twice the larger leg.
    review_distance_mm: Option<f64>,
}

impl From<WeldFacesArgs> for brep_render::engine_state::WeldFacePicks {
    fn from(args: WeldFacesArgs) -> Self {
        Self {
            faces: args.faces.unwrap_or_default(), members: args.members.unwrap_or_default(),
            leg_size: args.leg_size, leg_size2: args.leg_size2, review_distance_mm: args.review_distance_mm,
        }
    }
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
struct ApplyWeldFacesArgs {
    picks: WeldFacesArgs,
    preview_key: String,
    /// The indexes of the checked rows in the current preview.
    accepted: Vec<usize>,
}

fn weld_faces_review(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldFacesArgs = parse_args(args)?;
    let report = ctx.app.docs.engine().review_weld_faces(&args.into())?;
    serde_json::to_value(report).map(Outcome::Done).map_err(|error| error.to_string())
}

fn weld_faces_apply(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: ApplyWeldFacesArgs = parse_args(args)?;
    ctx.app.docs.engine_mut().apply_weld_faces(&args.picks.into(), &args.preview_key, &args.accepted)
        .map(Outcome::Done)
}

fn weld_faces_schema() -> Value {
    use super::schema_dsl::{array, closed_object_all, vector};
    let names = json!({"type":"array","minItems":2,"maxItems":2,"items":{"type":"string"}});
    let row = closed_object_all(json!({
        "index":{"type":"integer","minimum":0},"faces":names,"members":names,
        "edge":{"type":["string","null"]},"reason":{"type":["string","null"]},
        "stations":{"anyOf":[{"type":"null"},{"type":"array","minItems":2,"maxItems":2,"items":vector(3)}]}
    }));
    closed_object_all(json!({
        "previewKey":{"type":"string"},"reviewDistanceMm":{"type":"number"},"rows":array(row)
    }))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldClashStart {
    /// Limit the focal deposits to these weld IDs. Other welds can
    /// still appear as the second operand. Omit to review every weld.
    welds: Option<Vec<String>>,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldClashJob {
    /// The job returned by weld_clash_start in the active document.
    job: u64,
}

fn weld_clash_start(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldClashStart = parse_args(args)?;
    let job = ctx.app.docs.engine_mut().start_weld_clash(args.welds.as_deref())?;
    Ok(Outcome::Done(json!({"job":job})))
}

fn weld_clash_start_schema() -> Value {
    super::schema_dsl::closed_object_all(json!({"job":{"type":"integer","minimum":1}}))
}

fn weld_clash_state(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldClashJob = parse_args(args)?;
    let state = ctx.app.docs.engine_mut();
    state.refresh_weld_clash();
    let report = state.weld_clash_report().filter(|report| report.job == args.job)
        .ok_or_else(|| format!("No weld clash review {} in this document.", args.job))?;
    serde_json::to_value(report).map(Outcome::Done).map_err(|error| error.to_string())
}

fn weld_clash_cancel(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    super::command::engine_call(ctx, args, |state, args: WeldClashJob| state.cancel_weld_clash(args.job))
}

fn weld_clash_report_schema() -> Value {
    use super::schema_dsl::{array, closed_object_all, vector};
    let names = || array(json!({"type":"string"}));
    let nullable_string = || json!({"type":["string","null"]});
    let count = || json!({"type":"integer","minimum":0});
    let participant = closed_object_all(json!({
        "solid":{"type":"string"}, "occurrencePath":nullable_string(), "present":{"type":"boolean"}
    }));
    let joint = closed_object_all(json!({
        "weld":{"type":"string"}, "status":{"type":"string"}, "beads":names(),
        "intendedContacts":array(participant)
    }));
    let operand = closed_object_all(json!({
        "body":{"type":"string"}, "weld":nullable_string(), "occurrence":nullable_string(),
        "hidden":{"type":"boolean"}
    }));
    let finding = closed_object_all(json!({
        "kind":{"enum":["overlap","touching","unverified","missingBead","missingParticipant","missingGeometry","ambiguousOwnership"]},
        "welds":names(), "operands":array(operand), "message":{"type":"string"},
        "volumeMm3":{"type":["number","null"]},
        "witnessMm":{"anyOf":[vector(3),{"type":"null"}]}
    }));
    closed_object_all(json!({
        "job":{"type":"integer","minimum":1},
        "phase":{"enum":["planning","checking","complete","cancelled","stale","failed"]},
        "stage":{"enum":["PREPARED","AS_WELDED","AS_MACHINED"]}, "joints":array(joint),
        "candidatePairs":count(), "exactCheckedPairs":count(), "skippedPairs":count(),
        "volumeToleranceMm3":{"type":"number"}, "findings":array(finding), "message":nullable_string()
    }))
}

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields,rename_all="camelCase")]
pub struct CalloutCoverage {
    pub view:String,
    /// Omit to review. Provide a subset of missing weld IDs to place linked callouts.
    pub add:Option<Vec<String>>,
}
fn coverage(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    let a:CalloutCoverage=parse_args(args)?;
    ctx.app.docs.engine_mut().callout_review(&a.view,&a.add.unwrap_or_default()).map(Outcome::Done)
}
fn coverage_schema() -> Value {
    let keys=["missing","duplicate","stale","textOnly","disabled","added"];
    let mut fields=json!({});
    for k in keys { fields[k]=json!({"type":"array","items":{"type":"string"}}); }
    json!({"type":"object","additionalProperties":false,"required":keys,"properties":fields})
}

use crate::panels::procedures::{self,PlanEdit};
fn weld_plan(ctx:&mut Ctx<'_>,args:Value) -> Result<Outcome,String> {
    procedures::update(ctx.app.docs.engine_mut(),parse_args(args)?).map(Outcome::Done)
}
use crate::panels::weld_qualification;
fn weld_qualification(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let book = weld_qualification::update(ctx.app.docs.engine_mut(), parse_args(args)?)?;
    serde_json::to_value(book).map(Outcome::Done).map_err(|error| error.to_string())
}

fn plan_schema()->Value {
    let record=serde_json::to_value(schemars::schema_for!(procedures::Procedure)).unwrap();
    json!({"type":"object","additionalProperties":false,"required":["records","assignments","sequence","stale"],
        "properties":{"records":{"type":"object","additionalProperties":record},
            "assignments":{"type":"object","additionalProperties":{"type":"string"}},
            "sequence":{"type":"array","items":{"type":"string"}},
            "stale":{"type":"array","items":{"type":"string"}}}})
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SpotReview {
    /// ID of a WELD.SPOT feature within the active history.
    pub id: String,
}

fn spot_stack(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome,String> {
    let args: SpotReview = parse_args(args)?;
    ctx.app.docs.engine().spot_stack(&args.id).map(Outcome::Done)
}

fn stack_layer_schema() -> Value {
    use super::schema_dsl::closed_object_all;
    let text = json!({"type":"string"});
    let number = json!({"type":"number"});
    closed_object_all(json!({
        "body":text,"occurrence":text,"material":{"type":["string","null"]},
        "entryFace":text,"exitFace":text,"entryMm":number,"exitMm":number,"thicknessMm":number,
        "edgeMm":number,"gapMm":{"type":["number","null"]},"inStack":{"type":"boolean"},
        "interface":{"type":"string","enum":["CONTACT","GAP","OVERLAP","END"]}
    }))
}

fn stack_schema() -> Value {
    use super::schema_dsl::{array,closed_object_all,vector};
    let text = json!({"type":"string"});
    let spot = closed_object_all(json!({"station":text,"point":vector(3),"inward":vector(3),
        "layers":array(stack_layer_schema()),"warnings":array(text.clone())}));
    closed_object_all(json!({"weld":text,"spots":array(spot)}))
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct SpotPointSetSave {
    /// A whole point set to import or replace by ID in one undo step.
    #[schemars(schema_with = "spot_point_set_input_schema")]
    set: SpotPointSet,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct SpotPointSetReview {
    /// ID of a saved point set.
    id: String,
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct SpotPointReattach {
    /// ID of a saved point set.
    id: String,
    /// ID of the point in that set.
    point: String,
    /// Exact scene name of the replacement stock face, including any occurrence prefix.
    face: String,
}

fn spot_point_sets(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    ctx.app.docs.engine().spot_point_sets().map(|sets| Outcome::Done(json!({"sets":sets})))
}

fn spot_point_set_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: SpotPointSetSave = parse_args(args)?;
    ctx.app.docs.engine_mut().save_spot_point_set(args.set).map(|set| Outcome::Done(json!({"set":set})))
}

fn spot_point_reattach(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: SpotPointReattach = parse_args(args)?;
    ctx.app.docs.engine_mut().reattach_spot_point(&args.id, &args.point, &args.face)
        .map(|set| Outcome::Done(json!({"set":set})))
}

fn spot_point_set_review(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: SpotPointSetReview = parse_args(args)?;
    ctx.app.docs.engine().review_spot_point_set(&args.id).map(Outcome::Done)
}

fn spot_attachment_schema() -> Value {
    use super::schema_dsl::{closed_object_all, nullable};
    let name = json!({"type":"string","minLength":1});
    nullable(closed_object_all(json!({"body":name,"face":name})))
}

fn spot_review_limits_schema() -> Value {
    let length = json!({"type":"number","minimum":0});
    super::schema_dsl::closed_object_optional(
        json!({"minEdgeMm":length,"maxGapMm":length}),
        &["minEdgeMm","maxGapMm"],
    )
}

fn spot_point_set_schema(saved: bool) -> Value {
    use super::schema_dsl::{array, closed_object_optional, vector};
    let name = json!({"type":"string","minLength":1});
    let optional: &[&str] = if saved {
        &["reviewLimits"]
    } else {
        &["attachment", "reviewLimits"]
    };
    let point = closed_object_optional(json!({
        "id":name,"point":vector(3),"inward":vector(3),"attachment":spot_attachment_schema(),
        "reviewLimits":spot_review_limits_schema()
    }), optional);
    closed_object_optional(json!({
        "format":{"type":"string","const":"brep-spot-points"},
        "version":{"type":"integer","const":1},
        "units":{"type":"string","const":"mm"},
        "coordinateSpace":{"type":"string","const":"DOCUMENT_WORLD"},
        "id":name,"points":array(point),"reviewLimits":spot_review_limits_schema()
    }), &["reviewLimits"])
}

fn spot_point_set_input_schema(_: &mut schemars::SchemaGenerator) -> schemars::Schema {
    spot_point_set_schema(false).try_into().expect("point set schema is an object")
}

fn spot_point_sets_schema() -> Value {
    super::schema_dsl::closed_object_all(json!({
        "sets":{"type":"object","additionalProperties":spot_point_set_schema(true)}
    }))
}

fn saved_spot_point_set_schema() -> Value {
    super::schema_dsl::closed_object_all(json!({"set":spot_point_set_schema(true)}))
}

fn spot_point_set_review_schema() -> Value {
    use super::schema_dsl::{array, closed_object_optional, vector};
    let text = json!({"type":"string"});
    let length = json!({"type":"number","minimum":0});
    let finding = closed_object_optional(json!({
        "kind":{"type":"string","enum":["EDGE_DISTANCE","LAYER_GAP"]},
        "body":text,"nextBody":text,"measuredMm":length,"limitMm":length
    }), &["nextBody"]);
    let spot = closed_object_optional(json!({
        "station":text,"point":vector(3),"inward":vector(3),"attachment":spot_attachment_schema(),
        "status":{"type":"string","enum":["UNASSIGNED","MISSING_BODY","MISSING_FACE","AMBIGUOUS_FACE",
            "NON_PLANAR","OFF_FACE","BOUNDARY","OUTSIDE_TRIM","NORMAL_MISMATCH","ATTACHMENT_ERROR","ATTACHED"]},
        "coincidentWith":{"type":["string","null"]},"layers":array(stack_layer_schema()),
        "warnings":array(text.clone()),"limitFindings":array(finding),
        "effectiveReviewLimits":spot_review_limits_schema()
    }), &["limitFindings","effectiveReviewLimits"]);
    closed_object_optional(json!({"set":text,"stage":{"type":"string","enum":["PREPARED","AS_WELDED","AS_MACHINED"]},
        "spots":array(spot),"reviewLimits":spot_review_limits_schema()}), &["reviewLimits"])
}

use crate::panels::gusset_pairs::{self, Template as GussetPairTemplate};

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct GussetPairPlace {
    /// Saved gusset pair name@revision.
    template: String,
    /// Exact planar face names in leg order.
    faces: [String; 2],
    /// Pair midpoint offset in mm along the first outward normal crossed with the second.
    #[serde(default)]
    offset: f64,
}

fn gusset_pair_list(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    gusset_pairs::list(ctx.app.docs.engine()).map(Outcome::Done)
}

fn gusset_pair_save(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let template: GussetPairTemplate = parse_args(args)?;
    gusset_pairs::save(ctx.app.docs.engine_mut(), template).map(Outcome::Done)
}

fn gusset_pair_place(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: GussetPairPlace = parse_args(args)?;
    gusset_pairs::place(ctx.app.docs.engine_mut(), &args.template, &args.faces, args.offset).map(Outcome::Done)
}

fn gusset_pair_library_schema() -> Value {
    let template = schema_of::<GussetPairTemplate>();
    super::schema_dsl::closed_object_all(json!({"templates":{"type":"object","additionalProperties":template}}))
}

fn gusset_pair_placement_schema() -> Value {
    use super::schema_dsl::{closed_object_all, vector};
    closed_object_all(json!({"template":{"type":"string"},
        "plates":{"type":"array","items":{"type":"string"},"minItems":2,"maxItems":2},
        "offsetsMm":vector(2)}))
}

use crate::panels::feet::{self,Foot};

#[derive(Deserialize,schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FootSeat {
    /// A saved name@revision.
    pub template:String,
    /// Rectangular planar end face in this part.
    pub seat:String,
    /// A straight outer edge of the seat along the foot width.
    pub edge:String,
}

fn foot_list(ctx:&mut Ctx<'_>,args:Value)->Result<Outcome,String> {
    let _:NoArgs=parse_args(args)?;
    feet::list(ctx.app.docs.engine()).map(Outcome::Done)
}

fn foot_save(ctx:&mut Ctx<'_>,args:Value)->Result<Outcome,String> {
    feet::save(ctx.app.docs.engine_mut(),parse_args(args)?).map(Outcome::Done)
}

fn foot_place(ctx:&mut Ctx<'_>,args:Value)->Result<Outcome,String> {
    let a:FootSeat=parse_args(args)?;
    feet::place(ctx.app.docs.engine_mut(),&a.template,&a.seat,&a.edge).map(Outcome::Done)
}

fn foot_library_schema()->Value {
    let record=serde_json::to_value(schemars::schema_for!(Foot)).unwrap();
    super::schema_dsl::closed_object_all(json!({"templates":{"type":"object","additionalProperties":record}}))
}

fn foot_placement_schema()->Value {
    let text=json!({"type":"string"});
    super::schema_dsl::closed_object_all(json!({"plate":text,"hole":text,"template":text,"size":text,
        "diameter":{"type":"number"},"netVolumeMm3":{"type":"number"}}))
}

use crate::panels::weld_inspections::{self,Entry as InspectionEntry};

fn inspection_read(ctx:&mut Ctx<'_>,args:Value)->Result<Outcome,String> {
    let _:NoArgs=parse_args(args)?;
    weld_inspections::read(ctx.app.docs.engine()).map(Outcome::Done)
}

fn inspection_append(ctx:&mut Ctx<'_>,args:Value)->Result<Outcome,String> {
    weld_inspections::append(ctx.app.docs.engine_mut(),parse_args(args)?).map(Outcome::Done)
}

fn inspection_schema()->Value {
    use super::schema_dsl::{array,closed_object_all};
    let text=json!({"type":"string"});
    let optional=json!({"type":["string","null"]});
    let entry=closed_object_all(json!({"state":text,"procedure":optional,"model":text,
        "disposition":text,"method":text,"reviewer":text,"date":text,"evidence":optional}));
    let row=closed_object_all(json!({"weld":text,"status":text,"revision":text,
        "model":text,"procedure":optional,"entries":array(entry)}));
    closed_object_all(json!({"welds":array(row)}))
}

fn weld_list(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    procedures::schedule(ctx.app.docs.engine()).map(Outcome::Done)
}

fn weld_joints(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    crate::panels::weld_joint_tree::read(ctx.app.docs.engine()).map(Outcome::Done)
}

#[derive(Deserialize, serde::Serialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldDrawingArgs {
    weld: String,
    sheet: String,
    placement: String,
    annotation: String,
}

fn weld_show_drawing(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldDrawingArgs = parse_args(args)?;
    ctx.app.docs.engine_mut().show_weld_on_sheet(
        &args.weld, &args.sheet, &args.placement, &args.annotation,
    )?;
    serde_json::to_value(args).map(Outcome::Done).map_err(|error| error.to_string())
}

#[derive(Deserialize, schemars::JsonSchema)]
#[serde(deny_unknown_fields)]
struct WeldImportArgs {
    packet: WeldPacket,
}

fn weld_packet(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let _: NoArgs = parse_args(args)?;
    let packet = weld_exchange::export(ctx.app.docs.engine())?;
    serde_json::to_value(PacketExport { packet })
        .map(Outcome::Done)
        .map_err(|error| error.to_string())
}

fn weld_import_done(result: Value) -> Result<Outcome, String> {
    serde_json::to_value(weld_exchange::import_result(result)?)
        .map(Outcome::Done)
        .map_err(|error| error.to_string())
}

fn weld_import(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let args: WeldImportArgs = parse_args(args)?;
    let batch = weld_exchange::import_batch(ctx.app.docs.engine(), args.packet)?;
    match ctx.app.docs.engine_mut().author_batch_begin(&batch)? {
        Some(result) => weld_import_done(result),
        None => {
            let handle = ctx.app.docs.active().handle().to_string();
            Ok(Outcome::Poll(Box::new(move |ctx: &mut Ctx<'_>| {
                let Some(engine) = ctx.app.docs.engine_of_handle_mut(&handle) else {
                    return Some(Err("document_unknown: the weld import document closed while evaluating".into()));
                };
                engine.author_batch_poll().map(|result| result.and_then(weld_import_done))
            })))
        }
    }
}

fn weld_joint_result_schema() -> Value {
    use super::schema_dsl::{array, closed_object_all};
    let text = json!({"type":"string"});
    let optional = json!({"type":["string","null"]});
    let reference = closed_object_all(json!({"name":text,"kind":optional}));
    let participant = closed_object_all(json!({"solid":text,"occurrencePath":optional,"present":{"type":"boolean"}}));
    let callout = closed_object_all(json!({"view":text,"annotation":text,"enabled":{"type":"boolean"}}));
    let drawing = closed_object_all(json!({"sheet":text,"sheetName":text,"placement":text,"view":text,"annotation":text}));
    let row = closed_object_all(json!({
        "id":text,"kind":text,"status":text,"procedure":optional,
        "references":array(reference),"participants":array(participant),"solvedFaces":array(text.clone()),
        "bodies":array(text),"callouts":array(callout),"drawings":array(drawing)
    }));
    closed_object_all(json!({
        "version":{"const":1},"stage":{"enum":["PREPARED","AS_WELDED","AS_MACHINED"]},
        "joints":array(row)
    }))
}

fn weld_list_result_schema() -> Value {
    use super::schema_dsl::closed_object_all;
    let mut estimate=json!({"type":["object","null"],"additionalProperties":false,
        "required":["arcMin","setupMin","depositedKg","allowanceKg","laborCost","currency","process","filler","fillerRevision","status"],
        "properties":{}});
    for key in ["arcMin","setupMin","depositedKg","allowanceKg","laborCost"] {
        estimate["properties"][key]=json!({"type":["number","null"]});
    }
    for key in ["currency","process","filler","fillerRevision","status"] {
        estimate["properties"][key]=json!({"type":["string","null"]});
    }
    let station_run = closed_object_all(json!({
        "bead":{"type":"string"},"side":{"enum":["Near","Far"]},
        "interval":{"type":"integer","minimum":1},"startMm":{"type":"number","minimum":0},
        "stopMm":{"type":"number","exclusiveMinimum":0}
    }));
    let row = json!({"type":"object","properties":{
        "procedure":{"type":["string","null"]},"estimate":estimate,"order":{"type":"integer"},
        "id":{"type":"string"},"type":{"type":"string"},"name":{"type":"string"},"size":{"type":"string"},
        "status":{"type":"string","enum":["MODELED","ANNOTATION","PREPARED","PARTIAL","CONSUMED","UNRESOLVED","SUPPRESSED","PENDING",
            "CUSTOM","DUPLICATE_FILLER","INVALID_FILLER","UNMEASURED_FILLER"]},
        "jointSolids":{"type":"array","items":{"type":"string"}},"preparedSolids":{"type":"array","items":{"type":"string"}},
        "depositedLength":{"type":["number","null"]},
        "stationRuns":{"type":"array","items":station_run,"minItems":1},
        "run":{"type":"string"},"seamLength":{"type":"number"},"bodies":{"type":"integer","minimum":0},
        "volume":{"type":"number"},"mass":{"type":"number"}},
        "required":["id","type","name","size","run","status","jointSolids","preparedSolids","depositedLength","seamLength","bodies","volume","mass"],"additionalProperties":false});
    json!({"type":"object","properties":{"csv":{"type":"string"},"welds":{"type":"array","items":row},"volume":{"type":"number"},"mass":{"type":"number"}},
        "required":["welds","volume","mass","csv"],"additionalProperties":false})
}

fn volume_result_schema() -> Value {
    json!({"type":"object","properties":{
        "ok":{"const":true},"target":{"type":"string"},"solidCount":{"type":"integer","minimum":1},
        "volume":{"type":"number"},"surfaceArea":{"type":"number"}
    },"required":["ok","target","solidCount","volume","surfaceArea"],"additionalProperties":false})
}

fn volume(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: VolumeArgs = parse_args(args)?;
    let v = parse(&ctx.app.docs.engine().volume_mode_json(a.name.as_deref(),a.gross));
    if v.get("ok") == Some(&Value::Bool(false)) {
        return Err(v.get("message").and_then(Value::as_str).unwrap_or("volume unavailable").to_string());
    }
    Ok(Outcome::Done(v))
}

fn mass_properties(ctx: &mut Ctx<'_>, args: Value) -> Result<Outcome, String> {
    let a: MassArgs = parse_args(args)?;
    let v = parse(&ctx.app.docs.engine().mass_properties_mode_json(a.name.as_deref(), a.density,a.gross));
    if v.get("ok") == Some(&Value::Bool(false)) {
        return Err(v.get("message").and_then(Value::as_str).unwrap_or("mass properties unavailable").to_string());
    }
    Ok(Outcome::Done(v))
}

pub static COMMANDS: &[CommandSpec] = &[
    app_command!("scene", "scene_entities", "Every resident solid with its face and edge names and vertex positions (the reference names feature parameters take), plus the scene listing.", NoArgs, scene_entities, Read, READ, scene_entities_result_schema),
    app_command!("scene", "pick", "Ranked pick candidates under a surface point (VERTEX > EDGE > FACE > PLANE > SOLID > COMPONENT). Does not change the selection.", PointArgs, pick, Read, READ, pick_result_schema),
    app_command!("scene", "draft_analysis", "The Draft Analysis view (Modeling > Blend > Draft Analysis): every shown face coloured by its draft against a pull and a minimum. Display only: never saved, never an undo step. `open` turns it on or off; `pullDirection` (a flat face, a datum plane or a straight edge; \"\" clears it), `flipPull` and `minAngle` (degrees) change what it reads with and turn it on. Answers the reading: the pull, its source, counts per class (positive, negative, needsDraft, straddle, cap) and each face's draft range (a curved face is sampled; `nearLimit` when its range ends within 0.05 deg of the minimum).", DraftAnalysisArgs, draft_analysis, Mutate, MUTATE_NOWAIT, draft_analysis_result_schema),
    app_command!("scene", "hover", "Set the hover highlight to whatever is under a surface point and return it.", PointArgs, hover, Mutate, MUTATE_NOWAIT, hover_result_schema),
    app_command!("scene", "select", "Replace the selection with one named entity: kind solid | face | edge | datum.", SelectArgs, select, Mutate, MUTATE_NOWAIT, selection_result_schema),
    app_command!("scene", "selection_set", "Replace the WHOLE selection with these named entities — the write twin of `selection`, and the way to put a multi-entity selection back (`select` takes one name). Vertices have no names and are not restored.", SelectionSetArgs, selection_set, Mutate, MUTATE_NOWAIT, selection_result_schema),
    app_command!("scene", "select_clear", "Clear the selection.", NoArgs, select_clear, Mutate, MUTATE_NOWAIT, selection_clear_result_schema),
    app_command!("scene", "selection_delete", "Delete what is selected, exactly as the Delete key does: the open sketch's or 3D sketch's selection, the eCAD editor's, the open sheet's held object, the selected PMI annotation, else the label-selected assembly constraint, the one selected component, or the feature selected from its history-tree row. Each goes through that object's own row Delete (one undo step). `deleted: false` when nothing is deletable.", NoArgs, selection_delete, Mutate, DESTRUCTIVE, selection_delete_result_schema),
    app_command!("scene", "selection", "The current selection `{solids, faces, edges, datums, vertices}`.", NoArgs, selection, Read, READ, selection_result_schema),
    app_command!("scene", "set_visible", "Show or hide a scene entity by name.", VisibleArgs, set_visible, Mutate, MUTATE_NOWAIT),
    app_command!("scene", "locate", "Where an entity is on the surface, in egui points: a face's triangle centroid, an edge's ARC-LENGTH midpoint, a vertex (by topoId), a solid's bbox centre — projected through the camera. A committed SKETCH is reached as `kind: \"solid\"` under its feature id; one with no mesh (an open chain, a points-only hole placement, a Helix) anchors on the midpoint of its longest edge, or on its first point. `under` is the ranked candidate list a DWELL there would open, filtered the way the viewport filters it; `rank` is this entity's place in that list. What a REGULAR click takes is `takes` — the nearest admitted candidate by depth, which is also what the hover highlight lights — and `reaches` says whether that is this entity; `occluded_by` is what the click would take instead. (A reference field's picker is unchanged and still takes the list's top candidate, so `takes` is that while one is open.) The list resolves a part to its OWNING SOLID where the filter admits only solids, so a face of a cylinder ranks 0 when the cylinder does. The bridge from a reference name to a pointer click, which `click_entity` and `drag_entity` spend.", LocateArgs, locate, Read, READ, locate_result_schema),
    app_command!("scene", "model_inspect", "The model summary: `solidCount`, `valid` (every solid passed the kernel's topology validation and measured), total `volumeMm3`, overall `boundsMm` {min, max} as {x, y, z}, `warnings`, and per solid {name, valid, issues, volumeMm3, boundsMm}. Null where the kernel could not give a number, with a warning; never an estimate.", NoArgs, model_inspect, Read, READ, model_inspect_result_schema),
    app_command!("scene", "volume", "Volume and surface area of one solid or of the model (gross includes internal resistance nuggets). Results are bit-identical to `mass_properties`' `volume` and `surfaceArea`, at about half its cost (no centroid, inertia or principal moments). For a check that reads only the volume.", VolumeArgs, volume, Read, READ, volume_result_schema),
    app_command!("scene", "mass_properties", "Volume, surface area, mass, centroid, inertia and principal moments of one solid or the whole model. Set gross to include internal resistance nuggets.", MassArgs, mass_properties, Read, READ, mass_properties_result_schema),
    app_command!("scene", "issue_members", "Assign persistent blank and finished piece marks from the current rebuild, optionally creating a drawing set. Returns the new issue and CSV.", IssueMembers, issue_members, Mutate, MUTATE, issue_schema),
    app_command!("scene", "stock_plan", "Read the issued stock groups, mark revision, and saved allocation with current or stale status, bars, ordered cuts, remnants, waste and shortages.", NoArgs, stock_plan, Read, READ, stock_plan_schema),
    app_command!("scene", "stock_plan_save", "Generate and save a finite-stock saw plan on the expected issued mark revision in one undo step. Enter inventory by stock group key. Kerf, trim per end, lengths and minimum remnant are in mm. Input quantities are retained.", SaveStockPlan, stock_plan_save, Mutate, MUTATE, stock_plan_schema),
    app_command!("scene", "cut_list", "Structural member blanks grouped by section, material, density and length, with angles from square, total row mass in kg when density resolves, and CSV.", NoArgs, cut_list, Read, READ, cut_list_result_schema),
    app_command!("scene", "bend_schedule", "Solved member bends in this part. Returns each directed arc, section data, modelled volume and centreline length, with authored stations for multi-span members. Company sections report code, revision, insertion datum and roll. Spatial company bends also report rotation-minimizing frame transport, rolled entry axes and the angle from the previous bend plane. Trimmed members report finished centreline length and both inward trim offsets. Members with a shop allowance report a planned blank length and finished centreline length.", NoArgs, bend_schedule, Read, READ, bend_schedule_schema),
    app_command!("scene", "weldment_state", "Set the document weldment view. Prepared omits deposits. Only as machined includes the suffix beginning at machiningStart after the last weld. Omit machiningStart to retain it or pass an empty string to clear.", WeldmentArgs, weldment_state, Mutate, MUTATE, weldment_schema),
    app_command!("scene", "weld_clash_start", "Start a background check of the current fabrication stage for exact clashes between weld deposits or between a deposit and an unrelated solid, including hidden solids. Omit welds to check all welds or pass focal weld IDs. Returns a transient job ID. Run after the document has settled.", WeldClashStart, weld_clash_start, Mutate, MUTATE_NOWAIT, weld_clash_start_schema),
    app_command!("scene", "weld_clash_state", "Read progress and findings for a weld clash review in the active document. Candidate pairs passed bounds and ownership filters, exact checked pairs include Boolean refusals, and skipped pairs include separated bounds, intended contacts and unavailable operands. Overlap volumes are in mm³ and witnesses are world-space mm. A cancelled or failed result is partial. A stale result needs a new review.", WeldClashJob, weld_clash_state, Read, READ, weld_clash_report_schema),
    app_command!("scene", "weld_clash_cancel", "Stop scheduling intersection batches for a running weld clash job. The current batch can finish in the background and its late result is ignored. Read weld_clash_state for partial findings and counts.", WeldClashJob, weld_clash_cancel, Mutate, MUTATE_NOWAIT),
    app_command!("scene", "weld_faces_review", "Review straight fitted fillets from selected joint faces or from whole members against neighbouring members. Returns each seam's named faces, edge and directed endpoints, with named findings for rows that cannot be fitted. Use the preview key and row indexes to apply checked seams.", WeldFacesArgs, weld_faces_review, Read, READ, weld_faces_schema),
    app_command!("scene", "weld_faces_apply", "Apply the checked fitted weld seams in one undo step using the current preview and original picks. Rechecks all checked welds together before saving. A changed preview or a failed deposit preserves the document.", ApplyWeldFacesArgs, weld_faces_apply, Mutate, MUTATE, batch_schema),
    app_command!("scene", "weld_candidates", "Review selected seam edges or shortlist possible contacts by selected body bounds. Only applying checks exact fit.", JointReview, joint_review, Read, READ, review_schema),
    app_command!("scene", "weld_batch", "Validate a batch of selected edges together. Apply one fitted fillet per edge in one undo group.", JointBatch, joint_batch, Mutate, MUTATE, batch_schema),
    app_command!("scene", "weld_coverage", "Review linked weld callouts in one view and optionally add selected missing leaders.", CalloutCoverage, coverage, Mutate, MUTATE, coverage_schema),
    app_command!("scene", "weld_qualification", "Read the versioned weld qualification book, append evidence for an exact procedure revision, or declare an ambiguous weld's joint family. Records carry a reviewer, date, allowed family and material pairs, and an inclusive stock thickness range in mm. An optional positions list declares geometric weld positions for this revision.", weld_qualification::Edit, weld_qualification, Mutate, MUTATE, schema_of::<weld_qualification::Book>),
    app_command!("scene", "weld_plan", "Read the fabrication plan or append a procedure revision, assign it to weld IDs and set an independent sequence. Supply travel rate, filler density, wire feed, wire diameter and shielding gas flow to include those inputs in saved job estimates.", PlanEdit, weld_plan, Mutate, MUTATE, plan_schema),
    app_command!("scene", "spot_stack", "Review a solved WELD.SPOT pattern at its history step. Lists stock in inward order, planar thickness, edge distance and gap in mm, with warnings. inStack identifies contiguous stock, not nugget penetration or acceptance.", SpotReview, spot_stack, Read, READ, stack_schema),
    app_command!("scene", "spot_point_sets", "List imported spot review point sets saved in the current document, keyed by set ID.", NoArgs, spot_point_sets, Read, READ, spot_point_sets_schema),
    app_command!("scene", "spot_point_set_save", "Import or replace a version 1 spot review point set by ID in one undo step. Supply document-world millimetres, unique point IDs and nonzero inward normals, with optional exact stock body and face names. Optional reviewLimits contains minEdgeMm, maxGapMm or both. A point can override either limit and inherits omitted fields from its set. Omit removed points when replacing the set.", SpotPointSetSave, spot_point_set_save, Mutate, MUTATE_NOWAIT, saved_spot_point_set_schema),
    app_command!("scene", "spot_point_reattach", "Change the attachment of a saved spot to the named stock face in the native application. Uses the same active-stage check as Use selected face in the BOM. The authored world point must be inside the planar face and its inward normal must match. Returns the updated set. A changed attachment is one undo step.", SpotPointReattach, spot_point_reattach, Mutate, MUTATE_NOWAIT, saved_spot_point_set_schema),
    app_command!("scene", "spot_point_set_review", "Review imported positions against planar stock in the active history and fabrication view. Reports attachment status, coincident IDs and read-only stack measurements. Reports set limits and effectiveReviewLimits for points with overrides in mm. Lists each out-of-limit measurement separately from geometry warnings.", SpotPointSetReview, spot_point_set_review, Read, READ, spot_point_set_review_schema),
    app_command!("scene", "gusset_pair_templates", "List saved gusset pair revisions in the current document, keyed by name@revision.", NoArgs, gusset_pair_list, Read, READ, gusset_pair_library_schema),
    app_command!("scene", "gusset_pair_template_save", "Save an immutable gusset pair revision with both leg lengths, plate thickness and centre spacing in mm.", GussetPairTemplate, gusset_pair_save, Mutate, MUTATE_NOWAIT, gusset_pair_library_schema),
    app_command!("scene", "gusset_pair_place", "Place two editable gussets on the same ordered planar seats in a member part. Both plates must fit before placement commits in one undo step.", GussetPairPlace, gusset_pair_place, Mutate, MUTATE, gusset_pair_placement_schema),
    app_command!("scene", "foot_templates", "List mounting foot templates by name@revision in this document.", NoArgs, foot_list, Read, READ, foot_library_schema),
    app_command!("scene", "foot_template_save", "Save a new mounting foot revision with four holes. Supply the shop size name and every dimension in mm including the diameter.", Foot, foot_save, Mutate, MUTATE, foot_library_schema),
    app_command!("scene", "foot_place", "Copy a mounting foot onto a rectangular seat and drill it with a separate through Hole in one undo step.", FootSeat, foot_place, Mutate, MUTATE, foot_placement_schema),
    app_command!("scene", "weld_inspections", "Read inspection history, model and procedure linkage, and the revision token for each weld. Only CURRENT dispositions apply. Never infer acceptance from geometry.", NoArgs, inspection_read, Read, READ, inspection_schema),
    app_command!("scene", "weld_inspection_append", "Record a supplied inspection decision on a modeled weld. Use its current weld_inspections revision token, method, reviewer, YYYY-MM-DD date and optional evidence reference.", InspectionEntry, inspection_append, Mutate, MUTATE, inspection_schema),
    app_command!("scene", "weld_list", "Weld schedule and CSV. Includes status, joint and prepared solids, complete seam length, deposited length, symbol size and run, generated beads and custom filler, volume and mass. A solved station-controlled fillet also reports each side, bead, interval and directed start and stop in mm, in natural path order.", NoArgs, weld_list, Read, READ, weld_list_result_schema),
    app_command!("scene", "weld_joints", "Read the current document's weld joint tree. Uses weld feature IDs, the active fabrication stage, authored references, solved participants and fitted faces where available, bead and custom filler bodies, procedure revision, linked PMI callouts and their drawing placements.", NoArgs, weld_joints, Read, READ, weld_joint_result_schema),
    app_command!("scene", "weld_show_drawing", "Open the drawing and accent a weld callout in its exact placement. Use the weld, sheet, placement and annotation IDs returned by weld_joints. The callout must be drawn in that placement.", WeldDrawingArgs, weld_show_drawing, Mutate, MUTATE_NOWAIT, schema_of::<WeldDrawingArgs>),
    app_command!("scene", "weld_packet", "Make a version 1 internal weld JSON packet from a trailing group of fillet, groove or custom welds. Carries authored parameters, references and the matching preparation and occurrence poses in document-world millimetres.", NoArgs, weld_packet, Read, READ, schema_of::<PacketExport>),
    app_command!("scene", "weld_import", "Rebuild a version 1 weld JSON packet in its matching weld-free preparation. Validates exact references, IDs, units and occurrence poses, then applies the entire batch as one undo step or restores the document after a refusal.", WeldImportArgs, weld_import, Mutate, MUTATE, schema_of::<ImportedWelds>),
];

