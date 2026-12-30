//! Shared feature parameters, reference resolution, and solid operations.

use rustc_hash::FxHashSet;

use crate::feature_pipeline::{
    FeatureRefusal,
    AddedSolid, Axis, EdgeRef, FaceRef, FeatureContext, FeatureResult, Frame, SketchProfile,
};
use crate::{AffineTransform, BooleanOperation, BooleanOptions, BrepSolid, KernelRefusal, KernelStage, NurbsCurve, OrRefuse, Vec3, transform_brep};

/// The one sentence every direction-reference field's hint carries (Pattern
/// and Pattern Component `directionRef`, Waypoint `directionRef`), so the
/// dialogs and the docs say the same thing about what a pick means. It
/// matches the resolvers: a plane or planar face resolves to its normal, an
/// edge to its start-to-end chord.
pub const DIRECTION_FROM_REFERENCE: &str =
    "A plane or planar face gives its normal; an edge or sketch line gives the direction from its start to its end.";

/// Rotate a solid a half turn (180°) about the local X axis. This is a PROPER
/// rotation (determinant +1), so `transform_brep` preserves face winding and every
/// stamped face name. It realizes a NEGATIVE directional dimension: a primitive
/// built along +Y with the value's MAGNITUDE is spun to occupy the -Y side, and a
/// partial revolve/torus sweep is spun to the opposite side — exactly the geometry
/// a signed value implies. `(x, y, z) -> (x, -y, -z)`.
pub fn rotate_half_turn_about_x(solid: BrepSolid) -> Result<BrepSolid, String> {
    let half_turn = AffineTransform::new([
        1.0, 0.0, 0.0, 0.0,
        0.0, -1.0, 0.0, 0.0,
        0.0, 0.0, -1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    ])?;
    transform_brep(&solid, half_turn, false)
}

/// Collect `(face_id, name)` for every NAMED face, in shell/face order.
pub fn collect_face_names(solid: &BrepSolid) -> Vec<(u64, String)> {
    let mut names = Vec::new();
    for shell in &solid.shells {
        for face in &shell.faces {
            if let Some(name) = &face.name {
                names.push((face.id, name.clone()));
            }
        }
    }
    names
}

/// Collect `(edge_id, name)` for every NAMED edge.
pub fn collect_edge_names(solid: &BrepSolid) -> Vec<(u64, String)> {
    solid
        .edges
        .iter()
        .filter_map(|edge| edge.name.as_ref().map(|name| (edge.id, name.clone())))
        .collect()
}

/// Stamp one face's operation-role metadata (`faceRole` + `operationFaceType`,
/// the established Sweep/Revolve convention the PMI dimension UI and tests read) into the
/// kernel scene-metadata store, keyed by face NAME so it follows the face
/// through booleans. Only the role keys are stamped — geometric metadata
/// (`faceType`/`surfaceType`) stays inferred from the surface on the read side.
pub fn stamp_face_role(face_name: &str, role: &str, op_type: &str) {
    let mut record = serde_json::Map::new();
    record.insert("faceRole".into(), serde_json::Value::String(role.into()));
    record.insert(
        "operationFaceType".into(),
        serde_json::Value::String(op_type.into()),
    );
    crate::feature_pipeline::scene_metadata::merge_record(face_name, &record, true);
}

/// Stamp the whole sweep-family role convention on a BUILT solid's named faces:
/// a name in `start_names`/`end_names` → `start_cap`/`STARTCAP` +
/// `end_cap`/`ENDCAP`, any other name ending in `wall_suffix` →
/// `sidewall`/`SIDEWALL`. Walking the actual faces (not the intended name list)
/// means an absent cap (full revolve) or a skipped axis wall never leaves a
/// phantom record in the store.
///
/// The lists are per-loop: each region of a multi-loop profile names its own
/// caps (`{cap_base}:L{loopId}_START`), so the role pass takes the whole list
/// rather than one name per end. A single-loop profile passes a one-element
/// slice — there was a `stamp_sweep_roles` wrapper for that, and every caller
/// went through this function instead, so it is gone.
pub fn stamp_sweep_roles_multi(
    solid: &BrepSolid,
    wall_suffix: &str,
    start_names: &[String],
    end_names: &[String],
) {
    sweep_roles(solid, wall_suffix, start_names, end_names).stamp();
}

/// The role records of [`stamp_sweep_roles_multi`], read but not written: for a
/// feature that builds twice, whose first body may not be the one that ships.
#[must_use = "nothing is recorded before `stamp`"]
pub struct SweepRoles(Vec<(String, &'static str, &'static str)>);

impl SweepRoles {
    pub fn stamp(self) {
        for (name, role, op_type) in &self.0 {
            stamp_face_role(name, role, op_type);
        }
    }
}

pub fn sweep_roles(solid: &BrepSolid, wall_suffix: &str, start_names: &[String], end_names: &[String]) -> SweepRoles {
    let role = |name: &str| {
        if start_names.iter().any(|start| start == name) {
            Some(("start_cap", "STARTCAP"))
        } else if end_names.iter().any(|end| end == name) {
            Some(("end_cap", "ENDCAP"))
        } else {
            name.ends_with(wall_suffix).then_some(("sidewall", "SIDEWALL"))
        }
    };
    let names = solid.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| face.name.as_deref());
    SweepRoles(names.filter_map(|name| role(name).map(|(role, op_type)| (name.to_string(), role, op_type))).collect())
}

/// The wall names of every sweep-style feature, beside [`CapNames`] for the
/// caps; defined with the construction kernel so Rib's slab spells its walls
/// through it too.
pub use crate::WallNames;

/// The per-loop cap names of one profile-swept feature, plus the CONTAINER names
/// they roll up into — the single place the per-loop cap convention is spelled,
/// shared by extrude/sweep/revolve/path-sweep/loft so the five stay byte-identical.
///
/// `{cap_base}:{loop key}_START` / `_END` per region (see [`ProfileLoop::key`]),
/// with `{cap_base}_START` / `_END` as the containers standing for all of them.
/// A SINGLE-loop profile is the special case that matters most for compatibility:
/// its one cap keys off its loop like any other, and its container has exactly one
/// member, so every reference stored before per-loop naming resolves to exactly
/// the face it always meant.
pub struct CapNames {
    /// Per region, in region order: `(start, end)`.
    pub per_loop: Vec<(String, String)>,
    pub start_container: String,
    pub end_container: String,
}

impl CapNames {
    /// Build the cap names for `regions` under `cap_base`.
    ///
    /// A region whose loop has no identity to key on (a FACE profile, a
    /// hand-built profile) keeps the un-keyed `{cap_base}_START/_END` spelling it
    /// has always had — such a profile is single-region, so there is nothing to
    /// disambiguate and every saved reference to it stays exact.
    pub fn new(cap_base: &str, regions: &[Vec<crate::feature_pipeline::ProfileLoop>]) -> Self {
        let per_loop = regions
            .iter()
            .map(|region| {
                match region.first().and_then(|outer| outer.key()) {
                    Some(key) => (
                        format!("{cap_base}:{key}_START"),
                        format!("{cap_base}:{key}_END"),
                    ),
                    None => (format!("{cap_base}_START"), format!("{cap_base}_END")),
                }
            })
            .collect();
        Self {
            per_loop,
            start_container: format!("{cap_base}_START"),
            end_container: format!("{cap_base}_END"),
        }
    }

    /// This feature's `(container, members)` pairs for [`register_added_grouped`].
    /// A container whose only member IS the container name (the un-keyed
    /// single-region case) is dropped — the face is reachable exactly, so there is
    /// no group to register.
    pub fn containers(&self) -> Vec<(String, Vec<String>)> {
        [
            (self.start_container.clone(), self.starts()),
            (self.end_container.clone(), self.ends()),
        ]
        .into_iter()
        .filter(|(container, members)| members.as_slice() != [container.clone()])
        .collect()
    }

    /// The INTERIOR cap names of a multi-segment sweep: one path SEGMENT's own
    /// pair for `region_index`, spelled `{cap_base}:{loop key}:{segment}_START/_END`.
    ///
    /// A sweep along several path segments builds one portion per segment, and
    /// every portion has two caps. The chain's own two ends keep the plain
    /// per-loop spelling ([`Self::per_loop`]); every cap BETWEEN two portions is
    /// a copy of the profile that the neighbouring portion's opposite cap cancels
    /// in the union, so it normally does not reach the result at all. Naming it
    /// after its segment anyway means that if a path ever leaves one standing
    /// (a chain that doubles back), it arrives with a name tied to the segment
    /// that built it instead of a positional `[n]` disambiguation.
    pub fn interior(&self, region_index: usize, segment: &str) -> (String, String) {
        let (start, end) = &self.per_loop[region_index];
        let start_base = start.strip_suffix("_START").unwrap_or(start);
        let end_base = end.strip_suffix("_END").unwrap_or(end);
        (
            format!("{start_base}:{segment}_START"),
            format!("{end_base}:{segment}_END"),
        )
    }

    /// All per-loop START names, for [`stamp_sweep_roles_multi`].
    pub fn starts(&self) -> Vec<String> {
        self.per_loop.iter().map(|(start, _)| start.clone()).collect()
    }

    /// All per-loop END names, for [`stamp_sweep_roles_multi`].
    pub fn ends(&self) -> Vec<String> {
        self.per_loop.iter().map(|(_, end)| end.clone()).collect()
    }
}

pub(super) fn parse_boolean_operation(operation: &str) -> Result<BooleanOperation, String> {
    match operation {
        "UNION" => Ok(BooleanOperation::Union),
        "SUBTRACT" => Ok(BooleanOperation::Subtract),
        "INTERSECT" => Ok(BooleanOperation::Intersect),
        other => Err(format!("unsupported boolean operation '{other}'")),
    }
}

/// The optional `boolean` param, parsed from `inputParams.boolean`.
struct BooleanParam {
    operation: String,
    targets: Vec<String>,
    merge_coplanar_faces: bool,
}

fn read_boolean_param(ctx: &FeatureContext) -> BooleanParam {
    let boolean = ctx.param("boolean");
    let operation = boolean
        .and_then(|value| value.get("operation"))
        .and_then(|value| value.as_str())
        .unwrap_or("NONE")
        .to_uppercase();
    let targets = boolean
        .and_then(|value| value.get("targets"))
        .and_then(|value| value.as_array())
        .map(|array| {
            array
                .iter()
                .filter_map(|entry| entry.as_str())
                .map(|name| name.trim().to_string())
                .filter(|name| !name.is_empty())
                .collect()
        })
        .unwrap_or_default();
    let merge_coplanar_faces = boolean
        .and_then(|value| value.get("mergeCoplanarFaces"))
        .and_then(|value| value.as_bool())
        .unwrap_or(true);
    BooleanParam {
        operation,
        targets,
        merge_coplanar_faces,
    }
}

/// What a boolean with an operation and NO picked target acts on (owner
/// 2026-11-07): "If there is only one solid body in a part … it should
/// automatically use the one existing solid … In cases where multiple solids
/// are in the part the user would have to pick the target."
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum ImplicitTarget {
    /// The part holds no solid: the body stands alone, as it always has.
    NoSolid,
    /// The part's only solid, used exactly as if the user had picked it.
    Sole(String),
    /// Two or more solids, sorted by name: nothing is guessed. The body stands
    /// alone and the feature reports that the user must pick the target.
    Several(Vec<String>),
}

/// The solids "in the part" that a no-target boolean may fall back to, sorted
/// by name: every solid the scene holds BEFORE this feature (the feature's own
/// body is never scene-resident while it finalizes), except the members of an
/// inserted assembly COMPONENT — component geometry is another part, fenced off
/// as modeling-feature input (`enforce_reference_fence`), so an implicit pick
/// must not reach it either. The kernel scene has no visibility or
/// construction state: a body hidden in the viewport is still in the part and
/// counts, so what a feature builds never depends on a display toggle.
pub(crate) fn implicit_target_candidates(scene: &crate::feature_pipeline::SceneMap) -> Vec<String> {
    let mut names: Vec<String> = scene
        .solids
        .keys()
        .filter(|name| !scene.is_component_owned(name))
        .cloned()
        .collect();
    names.sort();
    names
}

/// Classify the scene for a no-target boolean ([`ImplicitTarget`]).
pub(crate) fn implicit_boolean_target(scene: &crate::feature_pipeline::SceneMap) -> ImplicitTarget {
    let mut names = implicit_target_candidates(scene);
    match names.len() {
        0 => ImplicitTarget::NoSolid,
        1 => ImplicitTarget::Sole(names.remove(0)),
        _ => ImplicitTarget::Several(names),
    }
}

/// Whether a feature descriptor asks for the implicit target: its `boolean`
/// carries an operation (UNION/SUBTRACT/INTERSECT, or anything but NONE) and
/// no target name. Read by the history loop so the cache keys such a feature
/// on the part's solids — it names none of them, so the descriptor scan alone
/// would replay it after its implicit target changed, was renamed, or gained a
/// sibling. A HOLE's absent operation means SUBTRACT (its own default) and its
/// target entries may be `{ name }` objects; the BOOLEAN feature's `targets`
/// are its TOOLS, so it never asks.
pub(crate) fn wants_implicit_target(feature_type: &str, input_params: &serde_json::Value) -> bool {
    // A sheet-metal feature with no `sheet` works on the sole sheet body
    // (`sheet_body_name`), which its descriptor never names either: the
    // history-cache read trace found an auto-targeted cutout replayed against
    // a sheet that had since changed.
    if matches!(feature_type, "SM.CUTOUT" | "SM.MIRROR" | "SM.FILLET" | "SM.CHAMFER") {
        return single_reference_name(input_params.get("sheet")).is_none();
    }
    let is_hole = matches!(feature_type, "H" | "HOLE");
    if matches!(feature_type, "B" | "BOOLEAN") {
        return false;
    }
    let boolean = input_params.get("boolean");
    if boolean.is_none() && !is_hole {
        return false;
    }
    let operation = boolean
        .and_then(|value| value.get("operation"))
        .and_then(|value| value.as_str())
        .unwrap_or(if is_hole { "SUBTRACT" } else { "NONE" });
    if operation.eq_ignore_ascii_case("NONE") {
        return false;
    }
    let named = boolean
        .and_then(|value| value.get("targets"))
        .and_then(|value| value.as_array())
        .is_some_and(|array| {
            array.iter().any(|entry| {
                entry
                    .as_str()
                    .or_else(|| if is_hole { entry.get("name").and_then(|name| name.as_str()) } else { None })
                    .is_some_and(|name| !name.trim().is_empty())
            })
        });
    !named
}

/// The `fulfilment` a no-target boolean reports when the part holds several
/// solids: the body was built and stands alone, and the user must pick which
/// solid it booleans into. Shown as the feature's banner and tree leaf.
pub(crate) fn several_targets_fulfilment(operation: &str, solids: &[String]) -> crate::feature_pipeline::Fulfilment {
    let listed: Vec<String> = solids.iter().map(|name| format!("`{name}`")).collect();
    crate::feature_pipeline::Fulfilment {
        requested: Vec::new(),
        applied: Vec::new(),
        rejected: vec![crate::feature_pipeline::Rejected {
            name: "boolean".to_string(),
            kind: crate::feature_pipeline::RejectedKind::NothingSelected,
            reason: format!(
                "{} names no target and the part holds {} solids ({}): pick the target solid; the body stands alone until you do",
                operation.to_lowercase(),
                solids.len(),
                listed.join(", ")
            ),
        }],
        extended: Vec::new(),
        followed: Vec::new(),
    }
}

/// Say which picked boolean targets of a body-making feature are gone, and
/// that the body stands alone when all of them are.
fn note_lost_targets(result: &mut FeatureResult, targets: &[String], all_lost: bool) {
    let lost = result.unresolved.clone();
    result.note_lost_references(targets, &lost, if all_lost { ", so the body stands alone" } else { "" });
}

/// Resolve a no-target boolean in place: the sole solid becomes `targets`
/// (recorded on `result.boolean_auto_target`), several solids record the
/// pick-a-target fulfilment. Returns `false` when the body must stand alone.
fn apply_implicit_target(ctx: &FeatureContext, boolean: &mut BooleanParam, result: &mut FeatureResult) -> bool {
    match implicit_boolean_target(ctx.scene) {
        ImplicitTarget::NoSolid => false,
        ImplicitTarget::Sole(name) => {
            result.boolean_auto_target = Some(name.clone());
            boolean.targets = vec![name];
            true
        }
        ImplicitTarget::Several(names) => {
            result.fulfilment = Some(several_targets_fulfilment(&boolean.operation, &names));
            false
        }
    }
}
pub use crate::face_names::{ensure_unique_face_names, stamp_derived_edge_names};
#[allow(unused_imports)]
use crate::face_names::{collect_edge_face_names, edge_name_pair};


/// Suffix copied face names with `::{suffix}` and name the edges from the
/// renamed faces. This keeps copies distinct from their sources in the scene's
/// name lookup. Empty names are skipped.
pub fn namespace_copy_names(solid: &mut BrepSolid, suffix: &str) {
    for shell in &mut solid.shells {
        for face in &mut shell.faces {
            if let Some(name) = face.name.as_ref() {
                let trimmed = name.trim();
                if !trimmed.is_empty() {
                    face.name = Some(format!("{trimmed}::{suffix}"));
                }
            }
        }
    }
    stamp_derived_edge_names(solid);
}

/// THE place a feature publishes a body: register it as a single `AddedSolid`
/// under `name`. Only a component's members, which keep the names of their own
/// document, go by another road.
/// Deduplicates FACE names, then stamps the derived `{faceA}|{faceB}[n]` names
/// onto the edges (which embed the now-unique face names), so face AND edge
/// reference_selections both resolve uniquely against the scene.
pub fn register_added(base: BrepSolid, name: &str) -> AddedSolid {
    register_added_grouped(base, name, &[])
}

/// The faces a face-edit feature picked on ONE body.
pub(crate) struct PickedBody {
    pub handle: u32,
    pub name: String,
    pub face_ids: Vec<u64>,
}

impl PickedBody {
    /// `refusal`, saying which of several bodies refused. A feature that
    /// edits one body needs no such word: there is no other it could mean.
    pub fn refused(&self, refusal: FeatureRefusal, bodies: usize) -> FeatureRefusal {
        if bodies < 2 {
            return refusal;
        }
        let said = |message: &str| {
            format!("body `{}`: {message} (no body was changed; the faces of the other bodies can be edited in a feature of their own)", self.name)
        };
        match refusal {
            FeatureRefusal::Text(message) => FeatureRefusal::Text(said(&message)),
            FeatureRefusal::Typed(refusal) => refusal.with_message(|message| said(message)).into(),
        }
    }
}

/// Resolved faces sorted by the body they lie on: bodies and faces in the
/// order they were picked, a face listed twice taken once.
pub(crate) fn picked_faces_by_body(
    scene: &crate::feature_pipeline::SceneMap,
    resolved: &[(u32, u64)],
) -> Result<Vec<PickedBody>, String> {
    let mut bodies: Vec<PickedBody> = Vec::new();
    for &(handle, face_id) in resolved {
        if let Some(body) = bodies.iter_mut().find(|body| body.handle == handle) {
            if !body.face_ids.contains(&face_id) {
                body.face_ids.push(face_id);
            }
            continue;
        }
        let name = scene
            .solids
            .iter()
            .find(|(_, resident)| **resident == handle)
            .map(|(name, _)| name.clone())
            .ok_or("a selected face lies on a body the model no longer names")?;
        bodies.push(PickedBody { handle, name, face_ids: vec![face_id] });
    }
    Ok(bodies)
}

/// [`register_added`] plus CONTAINER groups: `containers` is
/// `(container_name, member_face_names)`, the un-keyed name a profile-swept
/// feature publishes for all of its per-loop faces at once (`{cap_base}_START`
/// standing for every `{cap_base}:L{id}_START`).
///
/// Members are resolved against the FINAL solid, so a face a boolean merged or
/// consumed simply drops out of its group, and a container whose members all
/// vanished registers nothing. Each container also gets the EDGE group implied by
/// it — see [`collect_edge_group_aliases`].
pub fn register_added_grouped(
    mut base: BrepSolid,
    name: &str,
    containers: &[(String, Vec<String>)],
) -> AddedSolid {
    ensure_unique_face_names(&mut base);
    stamp_derived_edge_names(&mut base);
    let face_names = collect_face_names(&base);
    let edge_names = collect_edge_names(&base);
    let face_groups = collect_face_groups(&face_names, containers);
    let mut edge_groups = collect_edge_group_aliases(&base, containers);
    collect_derived_edge_bases(&edge_names, &mut edge_groups);
    let handle = crate::register_solid_value(base);
    AddedSolid {
        handle,
        name: name.to_string(),
        face_names,
        edge_names,
        face_groups,
        edge_groups,
    }
}

/// What the scene is told of a body that keeps the names it has: a component's
/// member, named in its own document and put behind the component's id. The
/// caller sets the handle. Its edges have their bare pairs as groups like any
/// other body's, so a constraint stored on `ACOMP1:{faceA}|{faceB}` finds the
/// edge of that pair.
pub(crate) fn added_as_named(solid: &BrepSolid, name: &str) -> AddedSolid {
    let edge_names = collect_edge_names(solid);
    let mut edge_groups = Vec::new();
    collect_derived_edge_bases(&edge_names, &mut edge_groups);
    AddedSolid { name: name.to_string(), face_names: collect_face_names(solid), edge_names, edge_groups, ..AddedSolid::default() }
}

/// Publish each derived edge name's BASE — `{faceA}|{faceB}` without the `[n]`
/// — as a group standing for every edge that carries it.
///
/// [`stamp_derived_edge_names`] always appends the index, even where a face
/// pair meets along a single edge, so the bare base is never an edge name and a
/// reference stored as one resolves to nothing on its own. Bare bases are
/// exactly what a model saved against an UNSTAMPED solid holds — the standalone
/// Boolean feature published the imprint's raw `{faceA}|{faceB}` until it
/// started stamping like every other feature — so they must keep naming the
/// edges they always named.
///
/// The group carries every member, which is what [`SceneMap::resolve_edge`]
/// (single) and [`SceneMap::resolve_edge_group`] (fan-out) already read
/// correctly: a base one edge carries resolves everywhere, one several edges
/// carry stays ambiguous for a single-edge consumer and fans out for a
/// selection. A base an EXACT edge name already spells is left alone (both
/// resolvers try the exact map first, so it could never be reached), and so is
/// one a container alias already claims.
fn collect_derived_edge_bases(
    edge_names: &[(u64, String)],
    groups: &mut Vec<(String, Vec<String>)>,
) {
    use std::collections::{HashMap, HashSet};
    let taken: HashSet<&str> = groups.iter().map(|(name, _)| name.as_str()).collect();
    let exact: HashSet<&str> = edge_names.iter().map(|(_, name)| name.as_str()).collect();
    let mut bases: Vec<(String, Vec<String>)> = Vec::new();
    let mut place: HashMap<&str, usize> = HashMap::new();
    for (_, name) in edge_names {
        let Some(base) = edge_name_pair(name) else { continue };
        if taken.contains(base) || exact.contains(base) {
            continue;
        }
        let at = *place.entry(base).or_insert_with(|| {
            bases.push((base.to_string(), Vec::new()));
            bases.len() - 1
        });
        bases[at].1.push(name.clone());
    }
    groups.append(&mut bases);
}

/// Keep each container's member NAMES that actually survived onto the final
/// solid. Containers with no surviving member are dropped.
fn collect_face_groups(
    face_names: &[(u64, String)],
    containers: &[(String, Vec<String>)],
) -> Vec<(String, Vec<String>)> {
    let mut groups = Vec::new();
    for (container, members) in containers {
        let live: Vec<String> = members
            .iter()
            .filter(|member| face_names.iter().any(|(_, name)| name == *member))
            .cloned()
            .collect();
        if !live.is_empty() {
            groups.push((container.clone(), live));
        }
    }
    groups
}

/// The CONTAINER-name spelling of each derived edge name.
///
/// Derived edge names embed face names (`{faceA}|{faceB}[n]`), so keying the caps
/// renamed every cap-adjacent edge along with them — a saved fillet on the top
/// edge of a box references a name no face pair spells any more. This recomputes
/// each edge's derived name with every member face name replaced by its container
/// name, and registers THAT as an alias for the edge.
///
/// It mirrors [`stamp_derived_edge_names`] step for step — same adjacency, same
/// encounter order, same per-base counter, substitution applied BEFORE the pair is
/// sorted (a substituted name can sort differently from the one it replaced). So
/// when the mapping is 1:1 — every model with a single-loop profile, i.e. every
/// model saved before per-loop naming — the alias is byte-identical to the name
/// that solid's edges used to carry.
fn collect_edge_group_aliases(
    solid: &BrepSolid,
    containers: &[(String, Vec<String>)],
) -> Vec<(String, Vec<String>)> {
    use std::collections::HashMap;
    if containers.is_empty() {
        return Vec::new();
    }
    // member face name -> its container name.
    let mut container_of: HashMap<&str, &str> = HashMap::new();
    for (container, members) in containers {
        for member in members {
            container_of.insert(member.as_str(), container.as_str());
        }
    }

    let (edge_faces, encounter_order) = collect_edge_face_names(solid);

    let solid_name_fallback = "Solid".to_string();
    let mut base_counts: HashMap<String, usize> = HashMap::new();
    let mut aliases: HashMap<String, Vec<String>> = HashMap::new();
    let mut order: Vec<String> = Vec::new();
    for edge_id in encounter_order {
        let Some(edge) = solid.edges.iter().find(|edge| edge.id == edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let mut faces: Vec<String> = edge_faces
            .get(&edge_id)
            .map(|list| list.iter().filter(|name| !name.is_empty()).cloned().collect())
            .unwrap_or_default();
        // Substitute BEFORE sorting — a container name need not sort where the
        // member name it replaces did.
        let substituted = faces.iter().any(|name| container_of.contains_key(name.as_str()));
        for face in &mut faces {
            if let Some(container) = container_of.get(face.as_str()) {
                *face = (*container).to_string();
            }
        }
        faces.sort();
        let base = if faces.len() >= 2 {
            format!("{}|{}", faces[0], faces[1])
        } else {
            format!("{}|BOUNDARY", faces.first().unwrap_or(&solid_name_fallback))
        };
        let index = base_counts.entry(base.clone()).or_insert(0);
        let alias = format!("{base}[{index}]");
        *index += 1;
        // An edge touching no member face spells its own name — nothing to alias.
        // An edge whose alias IS its own name needs none either.
        let Some(live) = edge.name.clone() else { continue };
        if !substituted || live == alias {
            continue;
        }
        if aliases.entry(alias.clone()).or_default().is_empty() {
            order.push(alias.clone());
        }
        aliases.get_mut(&alias).expect("just inserted").push(live);
    }
    order
        .into_iter()
        .map(|alias| {
            let ids = aliases.remove(&alias).unwrap_or_default();
            (alias, ids)
        })
        .filter(|(_, ids)| !ids.is_empty())
        .collect()
}

/// Finalize several bodies using the optional boolean operation. An operation
/// with no picked target uses the part's only solid ([`ImplicitTarget`]).
/// Without an operation or resolved targets, register each body separately. Otherwise fold
/// bodies into the targets in order and use the first target's name. Missing
/// targets are reported in `unresolved` for the caller to repair.
pub fn finalize_solids(ctx: &FeatureContext, bodies: Vec<(String, BrepSolid)>) -> FeatureResult {
    let mut boolean = read_boolean_param(ctx);
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());

    let separate = |mut result: FeatureResult, bodies: Vec<(String, BrepSolid)>| {
        for (name, solid) in bodies {
            result.added.push(register_added(solid, &name));
        }
        result
    };

    if boolean.operation == "NONE" {
        return separate(result, bodies);
    }
    // No target picked: the part's only solid, or nothing (see `ImplicitTarget`).
    if boolean.targets.is_empty() && !apply_implicit_target(ctx, &mut boolean, &mut result) {
        return separate(result, bodies);
    }
    let operation = match parse_boolean_operation(&boolean.operation) {
        Ok(operation) => operation,
        Err(error) => return ctx.fail(error),
    };
    let resolved = resolve_solid_names(ctx.scene, &boolean.targets, &mut result.unresolved);
    note_lost_targets(&mut result, &boolean.targets, resolved.is_empty());
    if resolved.is_empty() {
        return separate(result, bodies);
    }
    let options = BooleanOptions {
        merge_coplanar_faces: boolean.merge_coplanar_faces,
        seam_rejoin_later_references: ctx.rejoin_references.map(<[String]>::to_vec),
        ..BooleanOptions::default()
    };
    let imprints = imprint_faces_of(&boolean, operation, bodies.iter().map(|(_, body)| body));
    let mut bodies = bodies.into_iter();
    let Some((_, first)) = bodies.next() else {
        return result; // no bodies at all (shouldn't happen; callers gate)
    };
    // Fold the first body through every target (mirrors `finalize_solid`), then
    // fold each remaining body into the running result (targets already merged in).
    let mut current = first;
    for (_, target_handle) in &resolved {
        let operand = crate::register_solid_value(current);
        let folded = crate::with_two_registered_solids(*target_handle, operand, |target, op_solid| {
            crate::boolean_operation(target, op_solid, operation, &options)
        });
        crate::free_registered_solid(operand);
        match folded {
            Ok(solid) => current = solid,
            Err(error) => return ctx.fail(format!("boolean {} failed: {error}", boolean.operation)),
        }
    }
    for (_, body) in bodies {
        match crate::boolean_operation(&current, &body, operation, &options) {
            Ok(solid) => current = solid,
            Err(error) => return ctx.fail(format!("boolean {} failed: {error}", boolean.operation)),
        }
    }
    if adds_no_solid(&current) {
        result.removed = resolved.into_iter().map(|(name, _)| name).collect();
        return result;
    }
    name_imprints(&mut current, &imprints);
    result.added.push(register_added(current, &resolved[0].0));
    result.removed = resolved.into_iter().map(|(name, _)| name).collect();
    result
}

/// Whether a folded boolean result is no solid at all: `BREP_BOOLEAN_EMPTY_ADDS_NONE`
/// (see `boolean::empty_result_adds_no_solid`) is on and the result has no faces (a
/// primitive that only touches the body it intersects, or a cut that leaves nothing). The
/// targets are then removed and nothing is added, as the Boolean feature does.
fn adds_no_solid(result: &BrepSolid) -> bool {
    super::boolean::empty_result_adds_no_solid() && result.shells.iter().all(|shell| shell.faces.is_empty())
}

pub fn finalize_solid(ctx: &FeatureContext, base: BrepSolid, base_name: &str) -> FeatureResult {
    finalize_solid_grouped(ctx, base, base_name, &[])
}


/// Whether the feature's `boolean` takes nothing away: none, or a union.
pub fn only_adds(ctx: &FeatureContext) -> bool {
    let operation = read_boolean_param(ctx).operation;
    operation == "NONE" || matches!(parse_boolean_operation(&operation), Ok(BooleanOperation::Union))
}

/// [`finalize_solid`] carrying CONTAINER groups (the profile-swept features'
/// per-loop cap roll-ups) onto whichever solid ends up registered — the base
/// itself, or the boolean's result when one is folded. Members that the boolean
/// consumed drop out of their group on their own (`register_added_grouped`
/// resolves members against the FINAL solid).
pub fn finalize_solid_grouped(
    ctx: &FeatureContext,
    base: BrepSolid,
    base_name: &str,
    containers: &[(String, Vec<String>)],
) -> FeatureResult {
    let mut boolean = read_boolean_param(ctx);
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());

    let stands_alone = boolean.operation == "NONE"
        || (boolean.targets.is_empty() && !apply_implicit_target(ctx, &mut boolean, &mut result));
    if stands_alone {
        result.added.push(register_added_grouped(base, base_name, containers));
        return result;
    }

    let operation = match parse_boolean_operation(&boolean.operation) {
        Ok(operation) => operation,
        Err(error) => return ctx.fail(error),
    };

    let resolved = resolve_solid_names(ctx.scene, &boolean.targets, &mut result.unresolved);
    note_lost_targets(&mut result, &boolean.targets, resolved.is_empty());

    // Nothing resolved: emit the base un-booleaned; `unresolved` signals the caller to
    // repair + re-dispatch (NOT a hard error — Stage 5 gate).
    if resolved.is_empty() {
        result.added.push(register_added_grouped(base, base_name, containers));
        return result;
    }

    let options = BooleanOptions {
        merge_coplanar_faces: boolean.merge_coplanar_faces,
        seam_rejoin_later_references: ctx.rejoin_references.map(<[String]>::to_vec),
        ..BooleanOptions::default()
    };
    let imprints = imprint_faces_of(&boolean, operation, std::iter::once(&base));
    // Fold, keeping the running result as a LOCAL owned BrepSolid: register only
    // the operand needed for the two-solid borrow, fold, free that operand — no
    // leaked intermediates. The base primitive is never itself scene-resident.
    let mut current = base;
    for (_, target_handle) in &resolved {
        let operand_handle = crate::register_solid_value(current);
        let folded = crate::with_two_registered_solids(*target_handle, operand_handle, |target, operand| {
            crate::boolean_operation(target, operand, operation, &options)
        });
        crate::free_registered_solid(operand_handle);
        match folded {
            Ok(solid) => current = solid,
            Err(error) => return ctx.fail(format!("boolean {} failed: {error}", boolean.operation)),
        }
    }

    if adds_no_solid(&current) {
        result.removed = resolved.into_iter().map(|(name, _)| name).collect();
        return result;
    }
    name_imprints(&mut current, &imprints);
    let result_name = resolved[0].0.clone();
    result
        .added
        .push(register_added_grouped(current, &result_name, containers));
    result.removed = resolved.into_iter().map(|(name, _)| name).collect();
    result
}

// ===========================================================================
// Imprints: a flush tool face names the piece it leaves on the target
// ===========================================================================
//
// A UNION with `mergeCoplanarFaces: false` and a tool face lying flush on a
// target face (a pin-1 marker disc flush with a package's top) splits the
// target face in two. The boolean names split pieces after the face they came
// from, the first piece keeping the name and the rest taking `_1`, `_2`, so the
// disc took the top's own name and the rest of the top became `{top}_1`: which
// half kept the name depended on the fragment order, and a colour on either
// followed it. Here the piece that IS the tool face's footprint takes the
// tool face's name, and the rest of the target face keeps the target's name.

/// One planar face of a boolean's tool, as [`name_imprints`] matches it.
pub(crate) struct ImprintFace {
    name: String,
    point: Vec3,
    normal: Vec3,
    area: f64,
    boundary: f64,
}

/// The tool faces a UNION with coplanar merging off may imprint: every named
/// planar face of `tools`. Empty for any other operation, or with merging on.
fn imprint_faces_of<'a>(
    boolean: &BooleanParam,
    operation: BooleanOperation,
    tools: impl Iterator<Item = &'a BrepSolid>,
) -> Vec<ImprintFace> {
    if boolean.merge_coplanar_faces || !matches!(operation, BooleanOperation::Union) {
        return Vec::new();
    }
    tools.flat_map(imprint_faces).collect()
}

/// Every named planar face of `solid` with its plane, area and boundary length.
pub(crate) fn imprint_faces(solid: &BrepSolid) -> Vec<ImprintFace> {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter_map(|face| {
            let name = face.name.as_deref().map(str::trim).filter(|name| !name.is_empty())?;
            let (point, normal) = planar_frame(face)?;
            Some(ImprintFace {
                name: name.to_string(),
                point,
                normal,
                area: crate::face_area(face).ok()?,
                boundary: crate::face_boundary_length(solid, face).ok()?,
            })
        })
        .collect()
}

/// A planar face's plane: a point on it and its unit normal (orientation not
/// read: a flush tool face faces the same way or the other).
fn planar_frame(face: &crate::FaceRecord) -> Option<(Vec3, Vec3)> {
    if !face.surface.is_affine().ok()? {
        return None;
    }
    let ([u0, u1], [v0, v1]) = (face.surface.domain_u().ok()?, face.surface.domain_v().ok()?);
    let (u, v) = ((u0 + u1) / 2.0, (v0 + v1) / 2.0);
    let normal = face.surface.normal(u, v).ok()?.normalized().ok()?;
    Some((face.surface.evaluate(u, v).ok()?, normal))
}

/// Give each split piece of `solid` that is exactly a tool face's footprint
/// (the same plane, area and boundary length) that tool face's name, then give
/// the target face's own name back to the one piece left of it. A face that
/// was not split, a tool face whose name the result already uses, and a match
/// that is not unique are left alone, so a boolean that imprints nothing reads
/// exactly as before.
pub(crate) fn name_imprints(solid: &mut BrepSolid, tools: &[ImprintFace]) {
    if tools.is_empty() {
        return;
    }
    let faces: Vec<(Option<String>, Option<(Vec3, Vec3)>)> = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| (face.name.clone(), planar_frame(face)))
        .collect();
    let names: FxHashSet<&str> = faces.iter().filter_map(|(name, _)| name.as_deref()).collect();
    // The face a split piece came from: `X` when `X_k` is also there, or `X`
    // for `X_k` when `X` is there.
    let split_base = |name: &str| -> Option<String> {
        if let Some((base, suffix)) = name.rsplit_once('_') {
            if !suffix.is_empty() && suffix.bytes().all(|b| b.is_ascii_digit()) && names.contains(base) {
                return Some(base.to_string());
            }
        }
        names
            .iter()
            .any(|other| {
                other.strip_prefix(name).and_then(|rest| rest.strip_prefix('_')).is_some_and(|suffix| {
                    !suffix.is_empty() && suffix.bytes().all(|b| b.is_ascii_digit())
                })
            })
            .then(|| name.to_string())
    };
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-7 * a.abs().max(b.abs()).max(1.0);

    // (face index, base, tool name)
    let mut renames: Vec<(usize, String, String)> = Vec::new();
    for tool in tools {
        if names.contains(tool.name.as_str()) {
            continue;
        }
        let mut matched = None;
        let mut count = 0;
        let flat = solid.shells.iter().flat_map(|shell| &shell.faces);
        for (index, (face, (name, frame))) in flat.zip(&faces).enumerate() {
            let (Some(name), Some((point, normal))) = (name.as_deref(), frame) else { continue };
            let Some(base) = split_base(name) else { continue };
            if normal.cross(tool.normal).length() > 1e-7
                || point.sub(tool.point).dot(tool.normal).abs() > 1e-7 * tool.boundary.max(1.0)
            {
                continue;
            }
            let (Ok(area), Ok(boundary)) = (crate::face_area(face), crate::face_boundary_length(solid, face)) else {
                continue;
            };
            if close(area, tool.area) && close(boundary, tool.boundary) {
                matched = Some((index, base));
                count += 1;
            }
        }
        if let (1, Some((index, base))) = (count, matched) {
            if !renames.iter().any(|(taken, _, _)| *taken == index) {
                renames.push((index, base, tool.name.clone()));
            }
        }
    }
    if renames.is_empty() {
        return;
    }
    let mut new_names: Vec<Option<String>> = faces.into_iter().map(|(name, _)| name).collect();
    for (index, _, tool) in &renames {
        new_names[*index] = Some(tool.clone());
    }
    // The target face's name goes back to what is left of it, when one piece is.
    let mut bases: Vec<&str> = renames.iter().map(|(_, base, _)| base.as_str()).collect();
    bases.sort_unstable();
    bases.dedup();
    for base in bases {
        if new_names.iter().any(|name| name.as_deref() == Some(base)) {
            continue;
        }
        let left: Vec<usize> = new_names
            .iter()
            .enumerate()
            .filter(|(_, name)| {
                name.as_deref().and_then(|name| name.strip_prefix(base)).and_then(|rest| rest.strip_prefix('_')).is_some_and(
                    |suffix| !suffix.is_empty() && suffix.bytes().all(|b| b.is_ascii_digit()),
                )
            })
            .map(|(index, _)| index)
            .collect();
        if let [only] = left[..] {
            new_names[only] = Some(base.to_string());
        }
    }
    let flat = solid.shells.iter_mut().flat_map(|shell| &mut shell.faces);
    for (face, name) in flat.zip(new_names) {
        face.name = name;
    }
}

// ===========================================================================
// Dressup edge/face selection — shared by fillet.rs (F) and chamfer.rs (CH)
// ===========================================================================
//
// Fillet and chamfer share selection resolution; chamfer alone validates its
// `direction`.
// Each feature owns its numeric parameters, kernel call, and abort policy.

/// One solid and sampled edge points for a fillet or chamfer operation.
pub struct BlendTarget {
    pub handle: u32,
    pub name: String,
    pub edge_points: Vec<Vec3>,
    /// Canonical names parallel to `edge_points`, used to name generated faces.
    /// Unnamed edges fall back to `E{edge_id}`.
    pub edge_names: Vec<String>,
    /// The selected edges' ids on the target solid, parallel to `edge_points`.
    pub edge_ids: Vec<u64>,
    /// The ids among `edge_ids` that were picked AS EDGES (not gathered from
    /// a picked face's boundary): what the fillet's "Follow tangent" grows.
    pub picked_edge_ids: Vec<u64>,
}

/// Says on the feature where a blend ends in a flat cap beside the blend on
/// another selected edge ([`crate::flat_cap_note`]). Reads the result only.
pub fn note_flat_caps(result: &mut FeatureResult, target: &BlendTarget, blend_names: &[String], blended: &BrepSolid, feature: &str, blend: &str) {
    let pairs = crate::with_registered_solid_typed(target.handle, |solid| {
        Ok::<_, crate::KernelRefusal>(crate::flat_cap_note::flat_caps_beside(solid, blended, &target.edge_ids, blend_names))
    })
    .unwrap_or_default();
    result.notes.extend(crate::flat_cap_note::note(feature, blend, &pairs, &target.edge_names));
}

/// Resolved blend selection; callers decide how to handle cross-solid input.
pub struct BlendSelection {
    /// Present when at least one reference resolves, all to the same solid.
    pub target: Option<BlendTarget>,
    pub multi_solid: bool,
    /// Missing edge/face names for the caller to repair and redispatch.
    pub unresolved: Vec<String>,
}

/// One resolved ref: which topology entity of the owning solid it names.
enum ResolvedRef {
    Edge(u64),
    Face(u64),
}

/// A `reference_selection` entry -> its name: a plain string, or an object with a
/// `name` field. No token-splitting / `[N]`-index /
/// snapshot-scoring — exact match only (contract rule 1 forbids the heuristic).
pub(crate) fn reference_name(value: &serde_json::Value) -> Option<String> {
    let raw = match value {
        serde_json::Value::String(text) => Some(text.as_str()),
        serde_json::Value::Object(map) => match map.get("name").and_then(|value| value.as_str()) {
            Some(name) => Some(name),
            // A live feature reference stored as `{"feature": "<id>"}` reads as
            // its `@feature:<id>` token.
            None => {
                let id = map.get("feature").and_then(|value| value.as_str())?.trim();
                return (!id.is_empty()).then(|| format!("{}{id}", crate::feature_pipeline::FEATURE_REF_PREFIX));
            }
        },
        _ => None,
    }?;
    let trimmed = raw.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_string())
}

/// The canonical scene name of an edge (`{faceA}|{faceB}[n]`, stamped by
/// `stamp_derived_edge_names`), used to name the blend face grown from it. An
/// unnamed / empty edge (e.g. a hand-built test solid never run through the
/// canonical pass) falls back to a deterministic `E{edge_id}` so parallel blend
/// faces still get DISTINCT, stable names.
fn edge_name_or_id(solid: &BrepSolid, edge_id: u64) -> String {
    solid
        .edges
        .iter()
        .find(|edge| edge.id == edge_id)
        .and_then(|edge| edge.name.clone())
        .filter(|name| !name.is_empty())
        .unwrap_or_else(|| format!("E{edge_id}"))
}

/// Midpoint of an edge's curve (`evaluate((t0 + t1) / 2)`) — the sample the kernel
/// decodes back to the edge.
fn sample_edge_midpoint(solid: &BrepSolid, edge_id: u64) -> Result<Vec3, String> {
    let edge = solid
        .edges
        .iter()
        .find(|edge| edge.id == edge_id)
        .ok_or_else(|| format!("dressup: edge {edge_id} not found on target solid"))?;
    let mid = (edge.t0 + edge.t1) * 0.5;
    edge.curve
        .evaluate(mid)
        .map_err(|error| format!("dressup: edge {edge_id} midpoint sample failed: {error}"))
}

/// Boundary edge ids of a face (its loops' coedges), deduped, skipping DEGENERATE
/// (pole) edges — "fillet a face" means "fillet all its real shared edges".
///
/// The SEAM of a cylindrical or conical face (an edge both of whose coedges lie
/// on that face) is skipped too: the surface runs on smoothly across it, so
/// there is no corner to blend, and picking the side of a cylinder means its
/// rims. Only the face expansion skips it; a seam picked as an edge is kept.
fn face_boundary_edges(solid: &BrepSolid, face_id: u64) -> Result<Vec<u64>, String> {
    let face = solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .find(|face| face.id == face_id)
        .ok_or_else(|| format!("dressup: face {face_id} not found on target solid"))?;
    let ruled_revolution = matches!(
        face.surface.analytic(),
        Some(crate::AnalyticSurface::RuledRevolution { .. })
    );
    let mut seams = FxHashSet::default();
    if ruled_revolution {
        let mut uses = FxHashSet::default();
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            if !uses.insert(coedge.edge_id) {
                seams.insert(coedge.edge_id);
            }
        }
    }
    let mut ids = Vec::new();
    let mut seen = FxHashSet::default();
    for loop_record in &face.loops {
        for coedge in &loop_record.coedges {
            if seams.contains(&coedge.edge_id) {
                continue;
            }
            let degenerate = solid
                .edges
                .iter()
                .find(|edge| edge.id == coedge.edge_id)
                .map(|edge| edge.degenerate)
                .unwrap_or(false);
            if degenerate {
                continue;
            }
            if seen.insert(coedge.edge_id) {
                ids.push(coedge.edge_id);
            }
        }
    }
    Ok(ids)
}

/// Resolve the `edges` `reference_selection` (EDGE and/or FACE names) against the
/// live scene-map and sample one 3D point per selected edge. Exact-match only;
/// misses accumulate into `unresolved`. Errs only on a genuine geometry/lookup
/// failure while sampling the resolved solid.
pub fn resolve_blend_selection(ctx: &FeatureContext) -> Result<BlendSelection, String> {
    let names = reference_names(ctx.param("edges"));

    let mut unresolved = Vec::new();
    let mut resolved: Vec<(u32, ResolvedRef)> = Vec::new();
    for name in names {
        // Exact edge, exact face, then the CONTAINER groups — a name a model
        // stored before per-loop cap naming stands for every face (or edge) the
        // feature built from that profile, so a fillet on "the end cap" of a
        // 3-loop extrude blends all three, and one on a single-loop extrude
        // blends the one face it always meant.
        let edges = ctx.scene.resolve_edge_group(&name);
        let faces = ctx.scene.resolve_face_group(&name);
        if edges.is_empty() && faces.is_empty() {
            unresolved.push(name);
            continue;
        }
        for edge in edges {
            resolved.push((edge.handle, ResolvedRef::Edge(edge.edge_id)));
        }
        for face in faces {
            resolved.push((face.handle, ResolvedRef::Face(face.face_id)));
        }
    }

    // Distinct owning handles among the resolved refs.
    let mut handles: Vec<u32> = resolved.iter().map(|(handle, _)| *handle).collect();
    handles.sort_unstable();
    handles.dedup();
    if handles.len() > 1 {
        return Ok(BlendSelection {
            target: None,
            multi_solid: true,
            unresolved,
        });
    }
    let Some(&handle) = handles.first() else {
        // Nothing resolved: `unresolved` carries the misses (rule 1); no target.
        return Ok(BlendSelection {
            target: None,
            multi_solid: false,
            unresolved,
        });
    };

    // Reverse-lookup the target's scene name — the result reuses it (loop
    // removes-then-adds, freeing the consumed handle), matching the established dressup naming
    // (`new Solid(kernel, { name: targetSolid.name })`).
    let name = ctx
        .scene
        .solids
        .iter()
        .find(|(_, &registered)| registered == handle)
        .map(|(name, _)| name.clone())
        .ok_or_else(|| format!("dressup: target handle {handle} has no scene name"))?;

    // Sample one point per selected edge; dedup edge ids GLOBALLY across all refs
    // (dedup spans the whole selection, not per-face) in a single short borrow.
    // The originating edge NAME is captured PARALLEL to each point so the grown
    // blend face can be named after the edge it came from.
    let (edge_points, edge_names, edge_ids, picked_edge_ids) = crate::with_registered_solid_str(handle, |solid| {
        let mut seen = FxHashSet::default();
        let mut picked = Vec::new();
        let mut points = Vec::new();
        let mut names = Vec::new();
        let mut ids = Vec::new();
        for (_, entity) in &resolved {
            match entity {
                ResolvedRef::Edge(edge_id) => {
                    if !picked.contains(edge_id) {
                        picked.push(*edge_id);
                    }
                    if seen.insert(*edge_id) {
                        points.push(sample_edge_midpoint(solid, *edge_id)?);
                        names.push(edge_name_or_id(solid, *edge_id));
                        ids.push(*edge_id);
                    }
                }
                ResolvedRef::Face(face_id) => {
                    for edge_id in face_boundary_edges(solid, *face_id)? {
                        if seen.insert(edge_id) {
                            points.push(sample_edge_midpoint(solid, edge_id)?);
                            names.push(edge_name_or_id(solid, edge_id));
                            ids.push(edge_id);
                        }
                    }
                }
            }
        }
        Ok((points, names, ids, picked))
    })?;

    Ok(BlendSelection {
        target: Some(BlendTarget {
            handle,
            name,
            edge_points,
            edge_names,
            edge_ids,
            picked_edge_ids,
        }),
        multi_solid: false,
        unresolved,
    })
}

/// The unselected edges that continue `selected` along OPEN tangent chains:
/// from each end vertex of each selected edge, walk the single other edge
/// whose tangent there continues the chain's (unit tangents within 1e-6 of
/// parallel, the blend's own conjugacy bar), until a vertex has no such edge
/// or more than one, the walk reaches a selected edge, or it closes. Returns
/// each added edge's `(id, midpoint sample, name)` in walk order; empty when
/// no selected edge ends inside a tangent chain.
///
/// A fillet that stops at a vertex where its edge runs on smoothly has no
/// clean end there when a mate's CARRIER changes across that vertex — the
/// cap plane normal to the edge can cross the mate's tangent seam with the
/// next surface (the 2026-10-14 bore-wall reports) — and every mainstream
/// kernel blends such a chain whole. So a walk starts only from a selected
/// end where the continuation's mates are not both on the selected edge's
/// own carriers: an end at a mere split of the same two surfaces caps
/// cleanly and is left as selected — unless nothing else meets that vertex.
/// There the two edges are one curve the boolean split (the cap-rim report,
/// 2026-10-25: a sculpted cap's rim in pieces 0.27 and 22.85 long, the user
/// picking the short one), both mates' next boundary edge is the same edge,
/// and no cap can be built (`shared_end_boundary`); the chain is walked on.
/// The fillet feature reads this only after the plain selection has refused,
/// as a one-time fallback.
pub fn open_tangent_chain_extension(solid: &BrepSolid, selected: &[u64]) -> Result<Vec<(u64, Vec3, String)>, String> {
    walk_tangent_chains(solid, selected, selected, TangentWalk::OpenExtension)
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum TangentWalk {
    OpenExtension,
    Fillet,
    Chamfer,
}

/// The fillet's "Follow tangent" option: every unselected edge on the G1
/// tangent chains through `seeds` (the edges picked as edges), closed loops
/// included, as `(id, midpoint sample, name)` in walk order, de-duplicated
/// against `selected` (the whole selection, face-gathered edges included)
/// and each other.
///
/// The rule is the open-chain walk's ([`open_tangent_chain_extension`])
/// without its first-step carrier guard, which exists only for the refusal
/// fallback: from each end vertex of each seed edge, take the single
/// other edge whose unit tangent there continues the chain's within 1e-6 of
/// parallel (the blend's own conjugacy bar). A walk stops at a sharp junction
/// (no tangent continuation), at an ambiguous one (more than one tangent
/// continuation), at an edge already taken (a selected edge, or the seed
/// again when the chain closes). A closed single-edge loop (a circle rim)
/// is its own whole chain and adds nothing. With
/// `BREP_FILLET_STOP_AT_CONVEXITY_CHANGE`, a collinear continuation of
/// opposite convexity also ends the walk.
pub fn tangent_chain_expansion(
    solid: &BrepSolid,
    seeds: &[u64],
    selected: &[u64],
) -> Result<Vec<(u64, Vec3, String)>, String> {
    walk_tangent_chains(solid, seeds, selected, TangentWalk::Fillet)
}

/// The one continuation a tangent walk takes from a vertex: among the
/// candidate edges' tangents leaving it, those within 1e-6 of parallel to
/// `onward`; `None` when there is none (a sharp junction ends the chain) or
/// more than one (an ambiguous junction ends it too).
pub(super) fn single_tangent_continuation(candidates: &[(u64, Vec3)], onward: Vec3) -> Option<u64> {
    let mut tangent = candidates.iter().filter(|(_, direction)| direction.dot(onward) >= 1.0 - 1e-6);
    let first = tangent.next()?;
    tangent.next().is_none().then_some(first.0)
}

/// At a saddle, a straight line can run from a ridge into a valley.
/// Only a definite change of sense stops the walk. A flat, mixed or
/// unreadable dihedral leaves the usual tangent rule in charge. With
/// `curved` a curved continuation is read the same way: the foot of a boss standing half over
/// the front of its block runs on, on one circle, into the overhang's rim.
fn line_changes_convexity(
    solid: &BrepSolid,
    vertex: u64,
    from: &crate::topology::EdgeRecord,
    to: &crate::topology::EdgeRecord,
    curved: bool,
) -> bool {
    let tol = crate::KernelTolerances::default();
    let line = |edge: &crate::topology::EdgeRecord| {
        let (a, b) = edge.curve.straight_segment(tol.model)?;
        b.sub(a).normalized().ok()
    };
    match (line(from), line(to)) {
        (Some(a), Some(b)) if a.cross(b).length() > tol.angular => return false,
        (Some(_), Some(_)) => {}
        _ if curved => {}
        _ => return false,
    }
    let convex = |edge_id| {
        let angle = brep_blend::fillet::scan_dihedral(solid, edge_id).ok()?;
        if angle.samples != brep_blend::fillet::DIHEDRAL_SCAN_STATIONS {
            return None;
        }
        let flat = std::f64::consts::PI;
        if angle.max_angle < flat - tol.angular {
            Some(true)
        } else if angle.min_angle > flat + tol.angular {
            Some(false)
        } else {
            None
        }
    };
    if !matches!((convex(from.id), convex(to.id)), (Some(x), Some(y)) if x != y) {
        return false;
    }
    // The scan samples the interiors. If the supports actually meet flush
    // at the joint the round can narrow to zero and carry on through it.
    let Some(joint) = solid.vertices.iter().find(|v| v.id == vertex) else { return false };
    let sharp = |id| {
        use brep_blend::fillet::analyze::{edge_and_faces, face_plane_normal};
        let (_, faces) = edge_and_faces(solid, id).ok()?;
        let [first, second] = faces[..] else { return None };
        let (_, n) = face_plane_normal(first, joint.point).ok()?;
        let (_, m) = face_plane_normal(second, joint.point).ok()?;
        Some(n.cross(m).length() > tol.angular)
    };
    sharp(from.id) == Some(true) && sharp(to.id) == Some(true)
}

pub(crate) fn walk_tangent_chains(
    solid: &BrepSolid,
    seeds: &[u64],
    selected: &[u64],
    walk: TangentWalk,
) -> Result<Vec<(u64, Vec3, String)>, String> {
    let follow = walk != TangentWalk::OpenExtension;
    // Whether the walk stops where the chain changes convexity, and whether it
    // reads curved continuations for that too.
    let (stop_at_flip, curved) = match walk {
        TangentWalk::Fillet => (
            crate::switch!("BREP_FILLET_STOP_AT_CONVEXITY_CHANGE", true),
            crate::switch!("BREP_FILLET_STOP_AT_CURVED_CONVEXITY_CHANGE", true),
        ),
        TangentWalk::Chamfer => {
            let stop = brep_blend::fillet::chamfer_corner_group();
            (stop, stop)
        }
        TangentWalk::OpenExtension => (false, false),
    };
    let tangent_at = |edge: &crate::topology::EdgeRecord, vertex: u64| -> Result<Vec3, String> {
        // The tangent pointing AWAY from `vertex`, into the edge.
        let at_start = edge.start_vertex_id == vertex;
        let t = if at_start { edge.t0 } else { edge.t1 };
        let tangent = edge.curve.unit_tangent(t, edge.t0, edge.t1)?;
        Ok(if at_start { tangent } else { tangent.scale(-1.0) })
    };
    let carriers = |edge_id: u64| -> Vec<&crate::NurbsSurface> {
        solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .filter(|face| face.loops.iter().flat_map(|lp| &lp.coedges).any(|coedge| coedge.edge_id == edge_id))
            .map(|face| &face.surface)
            .collect()
    };
    let changes_carrier = |from: u64, to: u64| -> bool {
        let own = carriers(from);
        !carriers(to)
            .iter()
            .all(|next| own.iter().any(|surface| crate::face_merge::same_surface(surface, next, 1e-9)))
    };
    // Only the chain's two edges meet `vertex` (a periodic face's seam, used
    // twice by its one face, does not count): a split of one curve.
    let seam = |edge_id: u64| -> bool {
        solid.shells.iter().flat_map(|shell| &shell.faces).any(|face| {
            face.loops.iter().flat_map(|lp| &lp.coedges).filter(|coedge| coedge.edge_id == edge_id).count() == 2
        })
    };
    let mere_split = |vertex: u64| -> bool {
        solid
            .edges
            .iter()
            .filter(|edge| !edge.degenerate && (edge.start_vertex_id == vertex || edge.end_vertex_id == vertex) && !seam(edge.id))
            .count()
            == 2
    };
    let mut taken: FxHashSet<u64> = selected.iter().chain(seeds).copied().collect();
    let mut added = Vec::new();
    for &seed in seeds {
        let Some(seed_edge) = solid.edges.iter().find(|edge| edge.id == seed) else { continue };
        if seed_edge.start_vertex_id == seed_edge.end_vertex_id || seed_edge.degenerate {
            continue;
        }
        for start in [seed_edge.start_vertex_id, seed_edge.end_vertex_id] {
            let mut current = seed_edge;
            let mut vertex = start;
            for _ in 0..if follow { solid.edges.len().max(128) } else { 128 } {
                // The chain's direction leaving `vertex` onward is minus the
                // current edge's tangent away from it.
                let onward = tangent_at(current, vertex)?.scale(-1.0);
                let mut candidates = Vec::new();
                for candidate in &solid.edges {
                    if candidate.id == current.id
                        || candidate.degenerate
                        || candidate.start_vertex_id == candidate.end_vertex_id
                        || (candidate.start_vertex_id != vertex && candidate.end_vertex_id != vertex)
                    {
                        continue;
                    }
                    candidates.push((candidate.id, tangent_at(candidate, vertex)?));
                }
                let Some(next_id) = single_tangent_continuation(&candidates, onward) else { break };
                let Some(next) = solid.edges.iter().find(|edge| edge.id == next_id) else { break };
                if !follow && current.id == seed && !changes_carrier(seed, next.id) && !mere_split(vertex) {
                    break;
                }
                if stop_at_flip && !taken.contains(&next.id) && line_changes_convexity(solid, vertex, current, next, curved) {
                    if crate::debug_flag!("BREP_DEBUG_FILLET_CHAIN_STOP") {
                        eprintln!("fillet chain stop at vertex {vertex}, edge {} to {}, seeds {seeds:?}", current.id, next.id);
                    }
                    break;
                }
                if !taken.insert(next.id) {
                    break;
                }
                added.push((next.id, sample_edge_midpoint(solid, next.id)?, edge_name_or_id(solid, next.id)));
                vertex = if next.start_vertex_id == vertex { next.end_vertex_id } else { next.start_vertex_id };
                current = next;
            }
        }
    }
    Ok(added)
}

/// Shared wall and corner prefix, `{featureID || 'F'}:BLEND`.
pub fn blend_face_base(id: &str) -> String {
    format!("{}:BLEND", if id.is_empty() { "F" } else { id })
}

/// Per-edge face name; distinct wall names keep derived blend-edge names stable.
pub fn blend_face_name(id: &str, edge_name: &str) -> String {
    format!("{}:{}", blend_face_base(id), edge_name)
}

/// Reject chamfer directions that depended on the removed mesh blend pipeline.
/// Fillet has no `direction` param: its blend side is always classified per edge.
pub fn require_blend_direction(ctx: &FeatureContext, operation: &str) -> Result<(), String> {
    let direction = ctx
        .param("direction")
        .and_then(|value| value.as_str())
        .map(|text| text.trim().to_uppercase())
        .filter(|text| !text.is_empty())
        .unwrap_or_else(|| "AUTO".to_string());
    if direction != "AUTO" && direction != "INSET" {
        return Err(format!(
            "{operation} direction '{direction}' belonged to the removed legacy mesh pipeline (only AUTO/INSET exist)"
        ));
    }
    Ok(())
}

/// Read a finite parameter value, falling back for missing/null entries or
/// evaluation errors. Used by features whose optional fields are lenient.
pub(super) fn number_or_default(ctx: &FeatureContext, key: &str, default: f64) -> f64 {
    match ctx.param(key) {
        None | Some(serde_json::Value::Null) => default,
        Some(_) => match ctx.number(key) {
            Ok(value) if value.is_finite() => value,
            _ => default,
        },
    }
}

/// An OPTIONAL numeric param: `None` when absent, else evaluated via
/// [`FeatureContext::number`] (a hard error on a broken expression, like the
/// primitive features). Used for the dressup gate/shape params (`inflate`,
/// `nudgeFaceDistance`, `radiusEnd`, `distance2`, `angle`).
pub fn optional_number(ctx: &FeatureContext, key: &str) -> Result<Option<f64>, String> {
    if ctx.param(key).is_some() {
        ctx.number(key).map(Some)
    } else {
        Ok(None)
    }
}

// ===========================================================================
// The ONE feature-transform convention (XFORM, ACOMP, gizmo write-back)
// ===========================================================================

/// Compose the row-major TRS matrix `[ RS | translate + pivot − RS·pivot ]`
/// with `R` the intrinsic `XYZ` Euler rotation (= `Rx·Ry·Rz`) and `S =
/// diag(scale)` — the SINGLE feature-transform compose. XFORM, the ACOMP
/// instance pose, and any solver/gizmo pose write-back must all speak this
/// convention; forking it would make the same stored angles place geometry
/// differently per consumer.
pub fn compose_trs_matrix(
    translate: [f64; 3],
    rotate_rad: [f64; 3],
    scale: [f64; 3],
    pivot: [f64; 3],
) -> [f64; 16] {
    let (a, b) = (rotate_rad[0].cos(), rotate_rad[0].sin());
    let (c, d) = (rotate_rad[1].cos(), rotate_rad[1].sin());
    let (e, f) = (rotate_rad[2].cos(), rotate_rad[2].sin());
    let (ae, af, be, bf) = (a * e, a * f, b * e, b * f);
    // Intrinsic 'XYZ' Euler rotation (row-major) = Rx·Ry·Rz.
    let r = [
        [c * e, -c * f, d],
        [af + be * d, ae - bf * d, -b * c],
        [bf - ae * d, be + af * d, a * c],
    ];
    // RS = R·diag(scale): scale each column (matches the standard TRS compose).
    let mut rs = [[0.0f64; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            rs[i][j] = r[i][j] * scale[j];
        }
    }
    let rs_pivot = [
        rs[0][0] * pivot[0] + rs[0][1] * pivot[1] + rs[0][2] * pivot[2],
        rs[1][0] * pivot[0] + rs[1][1] * pivot[1] + rs[1][2] * pivot[2],
        rs[2][0] * pivot[0] + rs[2][1] * pivot[1] + rs[2][2] * pivot[2],
    ];
    let tx = translate[0] + pivot[0] - rs_pivot[0];
    let ty = translate[1] + pivot[1] - rs_pivot[1];
    let tz = translate[2] + pivot[2] - rs_pivot[2];
    [
        rs[0][0], rs[0][1], rs[0][2], tx, //
        rs[1][0], rs[1][1], rs[1][2], ty, //
        rs[2][0], rs[2][1], rs[2][2], tz, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// Read a vec3 VALUE (array `[x,y,z]` or object `{x,y,z}`); each component may
/// be a JSON number, an expression string (evaluated against the shared env),
/// or null/missing (→ default). `None`/`Null` as the whole value is the
/// default. Anything else is a loud error naming `key`. The shared reader for
/// TOP-LEVEL vec3 params (via [`FeatureContext::param`]) and NESTED ones (the
/// ACOMP `transform.translate` / `transform.rotateEulerDeg`).
pub fn vec3_from_value(
    env: &crate::feature_pipeline::Env,
    value: Option<&serde_json::Value>,
    key: &str,
    default: [f64; 3],
) -> Result<[f64; 3], String> {
    let Some(value) = value.filter(|value| !value.is_null()) else {
        return Ok(default);
    };
    let component = |slot: Option<&serde_json::Value>, fallback: f64| -> Result<f64, String> {
        match slot {
            None | Some(serde_json::Value::Null) => Ok(fallback),
            Some(serde_json::Value::Number(number)) => number
                .as_f64()
                .ok_or_else(|| format!("param `{key}` has a non-finite component")),
            Some(serde_json::Value::String(source)) => {
                let number = env
                    .eval(source)
                    .map_err(|error| format!("param `{key}`: {error}"))?;
                // An expression may evaluate to a NON-finite number (`1/0`) — that
                // must fail HERE, naming the slot, rather than travel on as a
                // point coordinate or reach `AffineTransform::new` as a nameless
                // "matrix must be finite".
                if !number.is_finite() {
                    return Err(format!(
                        "param `{key}`: `{source}` evaluated to {number}"
                    ));
                }
                Ok(number)
            }
            Some(other) => Err(format!(
                "param `{key}` component must be a number or expression, found {other}"
            )),
        }
    };
    if let Some(array) = value.as_array() {
        return Ok([
            component(array.first(), default[0])?,
            component(array.get(1), default[1])?,
            component(array.get(2), default[2])?,
        ]);
    }
    if value.is_object() {
        return Ok([
            component(value.get("x"), default[0])?,
            component(value.get("y"), default[1])?,
            component(value.get("z"), default[2])?,
        ]);
    }
    Err(format!("param `{key}` must be a vec3 array or object"))
}

// ===========================================================================
// Reference-name + geometric-input resolution shared by profile-consumers
// ===========================================================================

/// `inputParams.emptyOperands`: how a Boolean or a transform reads an operand
/// an earlier feature left empty ([`crate::feature_pipeline::SceneMap::emptied`]).
/// Absent or `"refuse"` (the default): the reference is refused by name
/// (`emptied_reference`). `"empty-set"`: the operand is the empty set, as in a
/// CSG language (the OpenSCAD import writes it); the feature drops it from its
/// `unresolved` list and applies the empty-set rules itself.
pub(crate) fn empty_operands_as_empty_set(ctx: &FeatureContext) -> Result<bool, String> {
    match ctx.param("emptyOperands") {
        None | Some(serde_json::Value::Null) => Ok(false),
        Some(serde_json::Value::String(mode)) if mode == "refuse" => Ok(false),
        Some(serde_json::Value::String(mode)) if mode == "empty-set" => Ok(true),
        Some(other) => Err(format!("param `emptyOperands` must be \"refuse\" or \"empty-set\", found {other}")),
    }
}

/// The schema entry of `emptyOperands` (never drawn).
pub(crate) fn empty_operands_schema() -> serde_json::Value {
    serde_json::json!({
        "type": "options",
        "label": "Empty operands",
        "options": ["refuse", "empty-set"],
        "default_value": "refuse",
        "hint": "An operand an earlier feature left empty: refuse by name, or read it as the empty set (written by the OpenSCAD import). Never drawn."
    })
}

/// Takes the names an earlier feature emptied out of `unresolved`; true when
/// there were any.
pub(crate) fn drop_emptied(ctx: &FeatureContext, unresolved: &mut Vec<String>) -> bool {
    let before = unresolved.len();
    unresolved.retain(|name| !ctx.scene.emptied.contains_key(name));
    unresolved.len() != before
}

/// Resolve exact names in selection order, retaining duplicates and appending misses.
pub(super) fn resolve_solid_names(
    scene: &crate::feature_pipeline::SceneMap,
    names: &[String],
    unresolved: &mut Vec<String>,
) -> Vec<(String, u32)> {
    let mut resolved = Vec::new();
    for name in names {
        // A live feature reference expands to what that feature makes NOW;
        // a feature that makes fewer solids leaves no unresolved names.
        if crate::feature_pipeline::feature_ref_id(name).is_some() {
            match scene.resolve_feature_ref(name) {
                Some(outputs) => resolved.extend(outputs),
                None => unresolved.push(name.clone()),
            }
            continue;
        }
        match scene.resolve_solid(name) {
            Some(handle) => resolved.push((name.clone(), handle)),
            None => unresolved.push(name.clone()),
        }
    }
    resolved
}

/// Use an explicit sheet selection, or the sole sheet-metal body in the scene.
/// Missing or ambiguous implicit targets remain unselected.
pub(super) fn sheet_body_name(ctx: &FeatureContext) -> Option<String> {
    first_reference_name(ctx.param("sheet")).or_else(|| {
        let mut bodies = ctx.scene.solids.iter().filter_map(|(name, &handle)| {
            crate::feature_pipeline::sheet_metal::get_tree(handle).map(|_| name.clone())
        });
        match (bodies.next(), bodies.next()) {
            (Some(only), None) => Some(only),
            _ => None,
        }
    })
}

/// Read a single selection without descending into nested arrays.
/// An empty first textual entry means no selection; later entries are ignored.
pub(super) fn single_reference_name(value: Option<&serde_json::Value>) -> Option<String> {
    let name = match value {
        Some(serde_json::Value::String(text)) => Some(text.clone()),
        Some(serde_json::Value::Array(array)) => array.iter().find_map(|entry| {
            entry
                .as_str()
                .or_else(|| entry.get("name").and_then(|name| name.as_str()))
                .map(str::to_string)
        }),
        Some(object @ serde_json::Value::Object(_)) => {
            object.get("name").and_then(|name| name.as_str()).map(str::to_string)
        }
        _ => None,
    }?;
    let trimmed = name.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_string())
}

/// The first reference name of a `reference_selection` param value (a plain
/// string, a `{name}` object, or an array of either — post-sanitization it is an
/// array). Exact match only; no `[N]` index / snapshot scoring.
pub fn first_reference_name(value: Option<&serde_json::Value>) -> Option<String> {
    fn one(value: &serde_json::Value) -> Option<String> {
        match value {
            serde_json::Value::Array(items) => items.iter().find_map(one),
            other => reference_name(other),
        }
    }
    value.and_then(one)
}

/// Normalize a PROFILE reference name to the canonical sketch id by THE
/// sketch-name rule ([`crate::feature_pipeline::sketch_alias_base`]): a committed
/// sketch is picked as `{sketch}:FACE` (its render-side display sheet, which the
/// kernel run never materializes) or stored as `{sketch}:PROFILE`; both name the
/// profile stored under `{sketch}`, and every profile consumer's resolve +
/// cap-naming + sketch-consume then uses that id. Resident SOLID faces are
/// `{solid}|{face}[n]` and end in neither suffix, so real faces pass through.
pub fn normalize_profile_alias(name: String) -> String {
    match crate::feature_pipeline::sketch_alias_base(&name) {
        Some(base) => base.to_string(),
        None => name,
    }
}

/// Names from an array-valued reference selection, preserving order and duplicates.
/// Missing and non-array values are ignored; entries use [`reference_name`].
pub(crate) fn reference_name_array(value: Option<&serde_json::Value>) -> Vec<String> {
    value
        .and_then(serde_json::Value::as_array)
        .map(|items| items.iter().filter_map(reference_name).collect())
        .unwrap_or_default()
}

/// ALL reference names of a `reference_selection` param, in order (a `multiple`
/// selection). Also accepts a single string or `{name}` object; empties are dropped.
pub fn reference_names(value: Option<&serde_json::Value>) -> Vec<String> {
    match value {
        Some(serde_json::Value::Array(items)) => items.iter().filter_map(reference_name).collect(),
        Some(other) => reference_name(other).into_iter().collect(),
        None => Vec::new(),
    }
}

/// Reference names with duplicates removed, retaining first-occurrence order.
pub(super) fn unique_reference_names(value: Option<&serde_json::Value>) -> Vec<String> {
    let mut seen = std::collections::HashSet::new();
    reference_names(value)
        .into_iter()
        .filter(|name| seen.insert(name.clone()))
        .collect()
}

/// `consumeProfileSketch` (default true) — the profile-consumers remove the sketch
/// after building, echoing its name into `removed` for the caller's display cleanup.
pub fn consume_profile_sketch(ctx: &FeatureContext) -> bool {
    !matches!(
        ctx.param("consumeProfileSketch"),
        Some(serde_json::Value::Bool(false))
    )
}

/// Echo the consumed sketch's base name (`{ref}` with any `:PROFILE` stripped) into
/// `result.removed` when `consumeProfileSketch` is set. Sketches register no scene
/// solid, so this only signals caller-side display cleanup.
pub fn consume_sketch(ctx: &FeatureContext, reference_name: &str, result: &mut FeatureResult) {
    if !consume_profile_sketch(ctx) {
        return;
    }
    consume_sketch_always(reference_name, result);
}

/// A sweep's PATH sketches are consumed like its profile sketch, under the same
/// `consumeProfileSketch` switch: a path line left standing after the sweep is
/// the sketch still on show, and where the path runs past the body it reads as
/// an edge drawn past its end. Only a 2D SKETCH is consumed: the reference (bare,
/// aliased, or one drawn segment `{sketch}:G{gid}`) must not be a resident edge,
/// and must name something that published both a frame and a path and is not a
/// solid. A resident edge, a helix or a spline used as the path stays. Consuming only takes the sketch off show;
/// a later feature still resolves its path, frame and points.
pub fn consume_path_sketches(ctx: &FeatureContext, path_names: &[String], result: &mut FeatureResult) {
    if !consume_profile_sketch(ctx) {
        return;
    }
    consume_path_sketches_ungated(ctx, path_names, result);
}

/// [`consume_path_sketches`] without its `consumeProfileSketch` gate, for a
/// feature whose switch has another name (Tube's `consumePathSketch`).
pub fn consume_path_sketches_ungated(ctx: &FeatureContext, path_names: &[String], result: &mut FeatureResult) {
    for reference in path_names {
        // A resident EDGE is never a sketch, whatever its name looks like: the
        // edge `Swp:Prof:G10_SW|Box_NX[0]` reads as "segment G10… of sketch Prof"
        // to the name rule below. Same order as `resolve_path`: a published
        // path first, then an edge.
        if ctx.scene.resolve_path(reference).is_none() && ctx.scene.resolve_edge(reference).is_some() {
            continue;
        }
        let base = sketch_base_name(ctx, crate::feature_pipeline::canonical_sketch_name(reference));
        let sketch = ctx.scene.resolve_frame(&base).is_some()
            && ctx.scene.resolve_path(&base).is_some()
            && ctx.scene.resolve_solid(&base).is_none();
        if sketch {
            consume_sketch_always(&base, result);
        }
    }
}

/// Sheet-metal contract: a sketch that fed a generated piece of geometry is
/// ALWAYS consumed (removed from the scene) — there is no keep-the-sketch
/// switch. Non-sheet-metal profile consumers keep the `consumeProfileSketch`
/// gate via `consume_sketch` above.
pub fn consume_sketch_always(reference_name: &str, result: &mut FeatureResult) {
    let base = crate::feature_pipeline::canonical_sketch_name(reference_name).to_string();
    if !result.removed.contains(&base) {
        result.removed.push(base);
    }
}

/// Map one profile loop's WORLD-space curves into the profile's own plane as
/// local `(u, v, 0)` curves: each control point `p` → `((p−origin)·x, (p−origin)·y, 0)`,
/// weights kept. A rigid in-plane change of frame, so rational curves (circles /
/// arcs) stay EXACT — the sheet-metal `Flat::holes` contract (hole loops in
/// flat-local coordinates at `z = 0`).
pub fn profile_loop_uv_curves(
    profile: &crate::feature_pipeline::SketchProfile,
    profile_loop: &crate::feature_pipeline::ProfileLoop,
) -> Result<Vec<NurbsCurve>, String> {
    let mut curves = Vec::with_capacity(profile_loop.curves.len());
    for curve in &profile_loop.curves {
        let mut control_points = Vec::with_capacity(curve.control_points.len());
        for cp in &curve.control_points {
            let delta = cp.point()?.sub(profile.origin);
            control_points.push(crate::Vec4::from_point(
                Vec3::new(delta.dot(profile.x_axis), delta.dot(profile.y_axis), 0.0),
                cp.w,
            ));
        }
        curves.push(NurbsCurve::new(
            curve.degree,
            curve.knots.clone(),
            control_points,
        )?);
    }
    Ok(curves)
}

/// Resolve a sweep/rib PATH reference to its ordered world curve chain: a SKETCH
/// path (`scene.resolve_path`), a single resident solid EDGE (its curve TRIMMED
/// to the edge — [`edge_curve`]), or a sketch GEOMETRY name `{sketchId}:G{gid}`
/// → the owning sketch's published chain (the tube.rs convention —
/// per-geometry curves are not scene-indexed, and a chain holding more than the
/// named segment defers loudly downstream). A consumer wanting one path curve
/// uses the chain when it is length 1.
pub fn resolve_path(ctx: &FeatureContext, name: &str) -> Result<Vec<NurbsCurve>, String> {
    if let Some(chain) = ctx.scene.resolve_path(name) {
        return Ok(chain.clone());
    }
    if let Some(edge) = ctx.scene.resolve_edge(name) {
        return Ok(vec![edge_curve(edge)?]);
    }
    if let Some((owner, geometry)) = name.rsplit_once(':') {
        if geometry.len() > 1 && geometry.starts_with('G') {
            if let Some(chain) = ctx.scene.resolve_path(owner) {
                return Ok(chain.clone());
            }
        }
    }
    Err(format!(
        "path '{name}' not found (no sketch path or resident edge)"
    ))
}

/// ONE segment of a resolved sweep path: the world curve, plus the SOURCE NAME
/// it came from (`{sketchId}:G{gid}` for a sketch geometry, the edge's own scene
/// name for a resident solid edge).
///
/// The name is the whole point: a feature that builds one PORTION per path
/// segment names that portion's faces after the segment, so adding, removing or
/// re-picking a path edge never renames a face built from a segment that did not
/// change. Naming by chain POSITION would renumber every downstream face the
/// moment a segment is inserted.
#[derive(Debug, Clone)]
pub struct PathSegment {
    pub name: String,
    pub curve: NurbsCurve,
    /// The segment's SCREW AXIS direction when its publisher knows it is a helix
    /// ([`SceneMap::resolve_path_segment_axes`]). Reversing the segment leaves it
    /// valid: a frame referenced to an axis does not depend on the axis' sign.
    pub axis: Option<Vec3>,
}

/// Resolve a `path` `reference_selection` — one name or MANY — to a single
/// ordered, head-to-tail connected chain of NAMED segments.
///
/// Each reference contributes its curves through [`resolve_path`] (a whole
/// SKETCH's published chain, a single `{sketchId}:G{gid}` sketch segment, or a
/// resident solid EDGE), and each curve carries a name: the publisher's
/// per-segment names when it published them
/// ([`SceneMap::resolve_path_segment_names`]), else the reference name itself
/// (a one-curve reference) or `{reference}[i]` (an unnamed multi-curve chain).
/// A curve already contributed under the same name is dropped, so selecting a
/// sketch AND one of its own segments is not a duplicate.
///
/// The segments are then CHAINED by endpoint coincidence: the first reference
/// seeds the chain in its natural orientation, the chain grows from its tail and
/// then from its head (mirroring the sketch chainer), and a segment that has to
/// run backwards to join is reversed. So the picking ORDER does not matter —
/// the same set of edges always yields the same chain. Any segment that reaches
/// neither end is a disconnected or branching selection, and is reported BY NAME
/// rather than silently dropped.
/// Resolve a `path` `reference_selection` to the sweep's own PATH TYPE: the
/// ordered chain [`resolve_path_chain`] produces, CLASSIFIED once
/// ([`crate::SweepPath`]) — open or closed, the plane it lies in if it lies in
/// one, and the continuity of every joint including a closed path's closing one.
///
/// Every sweep refusal that used to answer one of those questions for itself now
/// reads this: the builder's corner gate, the closed-path lane, and `SW`'s own
/// `translate` fold-back rule, which could previously only report a closed path
/// as the consequence it happened to notice (a segment that must reverse).
/// Resolution, order and orientation are unchanged — this classifies the chain
/// the resolver produced, it does not re-resolve or re-order it.
pub fn resolve_sweep_path(
    ctx: &FeatureContext,
    names: &[String],
) -> Result<crate::SweepPath, String> {
    let segments = resolve_path_chain(ctx, names)?;
    let mut curves = Vec::with_capacity(segments.len());
    let mut segment_names = Vec::with_capacity(segments.len());
    let mut axes = Vec::with_capacity(segments.len());
    for segment in segments {
        curves.push(segment.curve);
        segment_names.push(segment.name);
        axes.push(segment.axis);
    }
    crate::SweepPath::new(curves, segment_names)?
        .with_screw_axes(axes)
        .map_err(String::from)
}

pub fn resolve_path_chain(
    ctx: &FeatureContext,
    names: &[String],
) -> Result<Vec<PathSegment>, String> {
    let mut segments: Vec<PathSegment> = Vec::new();
    let mut seen: std::collections::HashSet<String> = std::collections::HashSet::new();
    for reference in names {
        let curves = resolve_path(ctx, reference)?;
        let published = ctx.scene.resolve_path_segment_names(reference);
        let published_axes = ctx.scene.resolve_path_segment_axes(reference);
        let single = curves.len() == 1;
        for (index, curve) in curves.into_iter().enumerate() {
            let name = published
                .and_then(|names| names.get(index).cloned().flatten())
                .filter(|name| !name.trim().is_empty())
                .unwrap_or_else(|| {
                    if single {
                        reference.clone()
                    } else {
                        format!("{reference}[{index}]")
                    }
                });
            let axis = published_axes
                .and_then(|axes| axes.get(index).copied().flatten())
                .map(|axis| axis.direction);
            if seen.insert(name.clone()) {
                segments.push(PathSegment { name, curve, axis });
            }
        }
    }
    if segments.is_empty() {
        return Err("path selection resolved to no curves".into());
    }
    chain_path_segments(segments)
}

/// Resolve a `reference_selection` of curves to the SEPARATE chains its picks
/// form: the picks are gathered as [`resolve_path_chain`] gathers them, grouped
/// by which ones touch end to end, and each group is ordered head to tail the
/// same way. The chains come in the order of their first pick. A selection that
/// forms one chain gives exactly [`resolve_path_chain`]'s result.
pub fn resolve_path_chains(
    ctx: &FeatureContext,
    names: &[String],
) -> Result<Vec<Vec<PathSegment>>, String> {
    let mut segments: Vec<PathSegment> = Vec::new();
    for reference in names {
        for segment in resolve_path_chain(ctx, std::slice::from_ref(reference))? {
            if !segments.iter().any(|seen| seen.name == segment.name) {
                segments.push(segment);
            }
        }
    }
    group_path_segments(segments)
}

/// `segments` grouped into the separate chains they form by touching end to
/// end, each chain ordered head to tail ([`resolve_path_chains`]' grouping, for
/// a caller that gathers its segments itself). The chains come in the order of
/// their first segment.
pub(super) fn group_path_segments(segments: Vec<PathSegment>) -> Result<Vec<Vec<PathSegment>>, String> {
    if segments.is_empty() {
        return Ok(Vec::new());
    }
    let ends: Vec<(Vec3, Vec3)> = segments
        .iter()
        .map(|segment| path_endpoints(&segment.curve))
        .collect::<Result<_, _>>()?;
    let scale = ends
        .iter()
        .flat_map(|(a, b)| [a, b])
        .map(|point| point.sub(ends[0].0).length())
        .fold(1.0_f64, f64::max);
    let tolerance = 1e-5 * scale;
    let touch = |a: &(Vec3, Vec3), b: &(Vec3, Vec3)| {
        [a.0, a.1].iter().any(|p| [b.0, b.1].iter().any(|q| p.sub(*q).length() <= tolerance))
    };
    // group[i]: the chain segment i belongs to, named by its first segment
    let mut group: Vec<usize> = (0..segments.len()).collect();
    loop {
        let mut changed = false;
        for i in 0..segments.len() {
            for j in 0..i {
                if group[i] != group[j] && touch(&ends[i], &ends[j]) {
                    let (low, high) = (group[i].min(group[j]), group[i].max(group[j]));
                    group.iter_mut().filter(|g| **g == high).for_each(|g| *g = low);
                    changed = true;
                }
            }
        }
        if !changed {
            break;
        }
    }
    let mut chains = Vec::new();
    let mut taken: Vec<Option<PathSegment>> = segments.into_iter().map(Some).collect();
    for first in 0..taken.len() {
        if group[first] != first {
            continue;
        }
        let members: Vec<PathSegment> = (first..taken.len())
            .filter(|index| group[*index] == first)
            .collect::<Vec<_>>()
            .into_iter()
            .map(|index| taken[index].take().expect("each segment in one chain"))
            .collect();
        chains.push(chain_path_segments(members)?);
    }
    Ok(chains)
}

/// A path curve's world endpoints (`(start, end)` at its domain ends).
fn path_endpoints(curve: &NurbsCurve) -> Result<(Vec3, Vec3), String> {
    let [t0, t1] = curve.domain()?;
    Ok((curve.evaluate(t0)?, curve.evaluate(t1)?))
}

/// Order `segments` head-to-tail (see [`resolve_path_chain`]). Segments that join
/// nothing are reported by name.
pub(crate) fn chain_path_segments(segments: Vec<PathSegment>) -> Result<Vec<PathSegment>, String> {
    if segments.len() < 2 {
        return Ok(segments);
    }
    let ends: Vec<(Vec3, Vec3)> = segments
        .iter()
        .map(|segment| path_endpoints(&segment.curve))
        .collect::<Result<_, _>>()?;
    // Scale-relative join tolerance, on the same footing as the sketch chainer's
    // absolute 1e-5: individually picked solid edges meet only to within the
    // tolerance their own builders left behind.
    let scale = ends
        .iter()
        .flat_map(|(a, b)| [a, b])
        .map(|point| point.sub(ends[0].0).length())
        .fold(1.0_f64, f64::max);
    let tolerance = 1e-5 * scale;
    let joins = |a: Vec3, b: Vec3| a.sub(b).length() <= tolerance;

    let mut used = vec![false; segments.len()];
    used[0] = true;
    // `(index, reversed)` in head-to-tail order, seeded on the FIRST picked
    // segment in its natural orientation.
    let mut order: Vec<(usize, bool)> = vec![(0, false)];
    let mut head = ends[0].0;
    let mut tail = ends[0].1;
    loop {
        // Closed chain: the tail returned to the head — stop before overshooting
        // into a segment attached at the seam (the sketch chainer's rule).
        if order.len() > 1 && joins(tail, head) {
            break;
        }
        if let Some((index, reversed, far)) = attach_path_segment(&ends, &used, tail, tolerance) {
            used[index] = true;
            order.push((index, reversed));
            tail = far;
            continue;
        }
        if let Some((index, reversed, far)) = attach_path_segment(&ends, &used, head, tolerance) {
            used[index] = true;
            // Walking head-ward: `attach_path_segment` orients tail-ward, so flip.
            order.insert(0, (index, !reversed));
            head = far;
            continue;
        }
        break;
    }
    let stranded: Vec<&str> = segments
        .iter()
        .zip(&used)
        .filter(|(_, used)| !**used)
        .map(|(segment, _)| segment.name.as_str())
        .collect();
    if !stranded.is_empty() {
        return Err(format!(
            "the selected path edges do not form ONE connected chain — {} joins neither \
             end of the chain the other selections form (a sweep path must be a single \
             head-to-tail run; select connected edges, or one branch at a time)",
            stranded.join(", ")
        ));
    }
    let mut chained = Vec::with_capacity(segments.len());
    let mut taken: Vec<Option<PathSegment>> = segments.into_iter().map(Some).collect();
    for (index, reversed) in order {
        let mut segment = taken[index].take().expect("each segment placed once");
        if reversed {
            segment.curve = segment.curve.reversed()?;
        }
        chained.push(segment);
    }
    Ok(chained)
}

/// The first unused segment with an endpoint at `cursor`, oriented to walk AWAY
/// from it: `(index, reversed, far_end)`. Index-order scan, deterministic.
fn attach_path_segment(
    ends: &[(Vec3, Vec3)],
    used: &[bool],
    cursor: Vec3,
    tolerance: f64,
) -> Option<(usize, bool, Vec3)> {
    for (index, (start, end)) in ends.iter().enumerate() {
        if used[index] {
            continue;
        }
        if start.sub(cursor).length() <= tolerance {
            return Some((index, false, *end));
        }
        if end.sub(cursor).length() <= tolerance {
            return Some((index, true, *start));
        }
    }
    None
}

/// Translate every curve of a profile loop by `offset` — the per-portion
/// placement a multi-segment sweep needs (each path segment sweeps a COPY of the
/// profile, moved to that segment's start).
pub fn translate_curves(curves: &[NurbsCurve], offset: Vec3) -> Result<Vec<NurbsCurve>, String> {
    curves
        .iter()
        .map(|curve| translate_curve(curve, offset))
        .collect()
}

/// The SKETCH PLANE governing a path/profile reference, if it has one: the
/// reference name itself (a SKETCH publishes its resolved frame under its own id)
/// or the owner prefix of a sketch-geometry name (`{sketchId}:G{gid}`,
/// `{sketchId}:PROFILE`, `{sketchId}:FACE`). `None` for a non-sketch reference —
/// a resident solid EDGE publishes no frame.
///
/// This is the plane a sketch was AUTHORED on, and it is the answer to every
/// "which way is out of this chain?" question a consumer would otherwise re-derive
/// from the chain's own bends: the re-derivation is sign-ambiguous (it follows the
/// order the segments happen to be drawn in), and for a chain with no bend at all —
/// a single straight segment — it does not exist. Consumed by the sheet-metal
/// contour flange, and by the rib.
pub fn sketch_plane_frame(ctx: &FeatureContext, names: &[String]) -> Option<Frame> {
    for name in names {
        if let Some(frame) = ctx.scene.resolve_frame(name) {
            return Some(frame);
        }
        if let Some((owner, _)) = name.rsplit_once(':') {
            if let Some(frame) = ctx.scene.resolve_frame(owner) {
                return Some(frame);
            }
        }
    }
    None
}

/// The base name a sketch-consuming feature should REMOVE for a reference: the
/// owning SKETCH for a sketch-geometry pick (`{sketchId}:G{gid}` whose owner
/// published a frame), else the raw reference name (`consume_sketch_always` applies
/// the sketch-name rule itself; non-sketch names are harmless display no-ops).
///
/// A viewport pick on a sketch's drawn SEGMENT stores `{sketchId}:G{gid}`, so
/// without this the consume would echo a name no display knows and the consumed
/// sketch would linger in the scene. Consumed by the sheet-metal contour flange,
/// and by the rib.
pub fn sketch_base_name(ctx: &FeatureContext, name: &str) -> String {
    if let Some((owner, tail)) = name.rsplit_once(':') {
        if tail.len() > 1 && tail.starts_with('G') && ctx.scene.resolve_frame(owner).is_some() {
            return owner.to_string();
        }
    }
    name.to_string()
}
pub use crate::trimmed_curve::trimmed_curve;


/// The world curve of one resident solid EDGE, TRIMMED to that edge's own
/// `[t0, t1]`.
///
/// An `EdgeRecord` carries a curve plus the subrange of it the edge actually
/// spans, and the two disagree constantly: every boolean and every dressup that
/// shortens an edge rewrites `t0`/`t1` and leaves the whole underlying curve in
/// place (a box edge whose end is eaten by a fillet keeps its full 20mm line and
/// records `t=[0, 0.8]`). A consumer that clones `record.curve` and reads its
/// DOMAIN therefore builds along a curve that runs past the edge the user picked
/// — a tube or a sweep that overshoots into thin air. Everything that turns a
/// picked edge into a path goes through here so that cannot happen once per
/// feature.
pub fn edge_curve(edge: EdgeRef) -> Result<NurbsCurve, String> {
    crate::with_registered_solid_str(edge.handle, |solid| {
        let record = solid
            .edges
            .iter()
            .find(|candidate| candidate.id == edge.edge_id)
            .ok_or_else(|| format!("edge {} not found on solid", edge.edge_id))?;
        trimmed_curve(&record.curve, record.t0, record.t1)
    })
}

/// Resolve a revolve/sweep axis from a resident solid EDGE: the axis passes through
/// the edge's start and runs along its chord (start → end). A straight edge is
/// exact; a curved edge yields its chord (best-effort, matching the established edge-axis use).
pub fn edge_axis(edge: EdgeRef) -> Result<Axis, String> {
    crate::with_registered_solid_str(edge.handle, |solid| {
        let record = solid
            .edges
            .iter()
            .find(|candidate| candidate.id == edge.edge_id)
            .ok_or_else(|| format!("edge {} not found on solid", edge.edge_id))?;
        let start = record.curve.evaluate(record.t0)?;
        let end = record.curve.evaluate(record.t1)?;
        let direction = end.sub(start).normalized()?;
        Ok(Axis {
            point: start,
            direction,
        })
    })
}

// ===========================================================================
// Hole-loop subtraction (multi-loop regions) shared by the profile-consumers
// ===========================================================================
//
// A [`SketchProfile`] region carries `region[0]` = outer boundary,
// `region[1..]` = its containment-classified holes. Every profile-consumer
// (extrude, sweep, revolve, path sweep, loft) builds each region's OUTER solid
// with its own sweep, cuts the region's holes with the SAME sweep via
// [`subtract_region_holes`], then unions the region solids
// ([`union_region_solids`]). The nesting FOREST machinery below stays general
// (a hole group may carry children), though the sketch classifier promotes an
// island inside a hole to its own region, so sketch-produced regions are flat.

/// Rigid-translate a curve by `offset` (homogeneous-safe: rational weights kept).
pub fn translate_curve(curve: &NurbsCurve, offset: Vec3) -> Result<NurbsCurve, String> {
    let mut control_points = Vec::with_capacity(curve.control_points.len());
    for cp in &curve.control_points {
        let cartesian = cp.point()?;
        control_points.push(crate::Vec4::from_point(cartesian.add(offset), cp.w));
    }
    NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)
}

/// One inner loop of a region with its DIRECTLY nested loops: `region[index]`
/// cuts material at even-odd `depth` 0; each child is one level deeper.
pub struct HoleGroup {
    /// Index into the region's loops (>= 1).
    pub index: usize,
    /// Nesting depth below the outer loop (0 = a direct hole).
    pub depth: usize,
    pub children: Vec<HoleGroup>,
}

/// Classify `region[1..]` into a containment FOREST. Loop `i` nests inside loop
/// `j` by the shared profile-containment predicate
/// ([`crate::feature_pipeline::loop_nesting`]: the exact curves sampled
/// adaptively in the profile's plane frame, a vote of interior points, points
/// on the other loop's boundary abstaining). Returns the depth-0 groups in loop
/// order.
pub fn hole_nesting(
    profile: &SketchProfile,
    region: &[crate::feature_pipeline::ProfileLoop],
) -> Result<Vec<HoleGroup>, String> {
    use crate::feature_pipeline::loop_nesting::{containment, sample_loops, PlaneFrame};
    let count = region.len().saturating_sub(1);
    if count == 0 {
        return Ok(Vec::new());
    }
    let curves: Vec<&[NurbsCurve]> = region[1..].iter().map(|l| l.curves.as_slice()).collect();
    let sampled = sample_loops(
        &curves,
        PlaneFrame {
            origin: profile.origin,
            x_axis: profile.x_axis,
            y_axis: profile.y_axis,
        },
    )?;
    // Pairwise containment + per-loop depth (# of loops containing it).
    let contains = containment(&sampled);
    let depths: Vec<usize> = (0..count)
        .map(|i| contains[i].iter().filter(|inside| **inside).count())
        .collect();
    Ok((0..count)
        .filter(|&i| depths[i] == 0)
        .map(|i| hole_group(i, &contains, &depths))
        .collect())
}

/// Build the [`HoleGroup`] rooted at inner-loop `i`: its children are the loops
/// directly inside it (contained by it, exactly one level deeper).
fn hole_group(i: usize, contains: &[Vec<bool>], depths: &[usize]) -> HoleGroup {
    let children = (0..depths.len())
        .filter(|&k| contains[k][i] && depths[k] == depths[i] + 1)
        .map(|k| hole_group(k, contains, depths))
        .collect();
    HoleGroup {
        index: i + 1,
        depth: depths[i],
        children,
    }
}

/// Stamp `{id}:HOLE:{key}` on every still-unnamed face of a hole cutter — the
/// extrude hole-cutter convention every profile-consumer shares (the boolean
/// propagates these names onto the cut walls). `key` is the hole loop's STABLE
/// identity ([`ProfileLoop::key`]), not its position, so adding or removing one
/// hole never renames another's walls. `segment` keys the name further for a
/// feature that cuts the SAME hole once per path segment (see [`hole_face_name`]).
pub fn name_hole_cutter_faces(cutter: &mut BrepSolid, id: &str, key: &str, segment: Option<&str>) {
    let name = hole_face_name(id, key, segment);
    for face in cutter
        .shells
        .iter_mut()
        .flat_map(|shell| shell.faces.iter_mut())
    {
        if face.name.is_none() {
            face.name = Some(name.clone());
        }
    }
}

/// A hole wall's face name: `{id}:HOLE:{key}`, and `{id}:HOLE:{key}:{segment}`
/// when the feature cuts the same hole once PER PATH SEGMENT (the multi-segment
/// sweep). The un-keyed spelling is then the CONTAINER standing for all of them,
/// exactly as it is for the per-loop caps.
pub fn hole_face_name(id: &str, key: &str, segment: Option<&str>) -> String {
    match segment {
        Some(segment) => format!("{id}:HOLE:{key}:{segment}"),
        None => format!("{id}:HOLE:{key}"),
    }
}

/// Boolean-subtract `cutter` from `body` with `merge_coplanar_faces` — the
/// hole-cut boolean (register both, subtract, free both).
pub fn subtract_solid(body: BrepSolid, cutter: BrepSolid) -> Result<BrepSolid, KernelRefusal> {
    let options = BooleanOptions {
        merge_coplanar_faces: true,
        ..BooleanOptions::default()
    };
    let body_handle = crate::register_solid_value(body);
    let cutter_handle = crate::register_solid_value(cutter);
    let cut = crate::with_two_registered_solids(body_handle, cutter_handle, |body, tool| {
        crate::boolean_operation(body, tool, BooleanOperation::Subtract, &options)
    });
    crate::free_registered_solid(body_handle);
    crate::free_registered_solid(cutter_handle);
    cut
}

/// Boolean-intersect `tool` with `body` with `merge_coplanar_faces` — the
/// [`subtract_solid`] twin (register both, intersect, free both).
pub fn intersect_solid(body: BrepSolid, tool: BrepSolid) -> Result<BrepSolid, KernelRefusal> {
    let options = BooleanOptions {
        merge_coplanar_faces: true,
        ..BooleanOptions::default()
    };
    let body_handle = crate::register_solid_value(body);
    let tool_handle = crate::register_solid_value(tool);
    let common = crate::with_two_registered_solids(body_handle, tool_handle, |body, tool| {
        crate::boolean_operation(body, tool, BooleanOperation::Intersect, &options)
    });
    crate::free_registered_solid(body_handle);
    crate::free_registered_solid(tool_handle);
    common
}

/// The straight-sweep hole cutter: the hole loop extruded into a prism that
/// clears BOTH caps (offset `margin` before the start plane, `2*margin`
/// over-long — the sheet-metal cutout pattern). `depth` scales the margin so a
/// nested island's prism strictly overhangs its parent hole's prism caps (no
/// coincident cutter-on-cutter cap faces); depth 0 is extrude's exact margin.
pub fn hole_prism(
    hole_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
    depth: usize,
) -> Result<BrepSolid, KernelRefusal> {
    let dir = direction.normalized().or_input(KernelStage::Collect, "direction")?;
    let span = distance.abs();
    let margin = span.max(1.0) * (depth as f64 + 1.0);
    let start_t = distance.min(0.0) - margin;
    let length = span + 2.0 * margin;
    let offset = dir.scale(start_t);
    let mut curves = Vec::with_capacity(hole_curves.len());
    for curve in hole_curves {
        curves.push(translate_curve(curve, offset).or_refuse(KernelStage::Collect, "translate_curve")?);
    }
    crate::extrude_profile_brep_per_curve(&curves, dir, length)
}

/// Subtract one hole loop from `body` as a through prism — extrude's
/// `subtract_hole`, verbatim (build the over-long prism, stamp
/// `{id}:HOLE:{index}` on its faces, boolean-subtract with coplanar merge). One
/// closed curve is a hole as good as any; a loop that bounds nothing is refused,
/// never left uncut without a word.
pub fn subtract_hole_prism(
    feature: &str,
    body: BrepSolid,
    hole_curves: &[NurbsCurve],
    direction: Vec3,
    distance: f64,
    id: &str,
    key: &str,
) -> Result<BrepSolid, String> {
    if hole_curves.is_empty() {
        return Err(format!("{feature}: hole {key} has no boundary curve"));
    }
    let mut cutter = hole_prism(hole_curves, direction, distance, 0)
        .map_err(|error| format!("{feature}: hole {key} cut failed: {error}"))?;
    name_hole_cutter_faces(&mut cutter, id, key, None);
    subtract_solid(body, cutter)
        .map_err(|error| format!("{feature}: hole {key} cut failed: {error}"))
}

/// Subtract every inner loop of `region` from `body`, nesting-aware: each
/// depth-0 hole becomes ONE cutter — its own swept solid minus its children's
/// sub-cutters (recursively). `build` sweeps `region[loop_index]` with the
/// FEATURE's own sweep (prism / revolve / path / loft); it receives the loop's
/// nesting depth for margin scaling. Cutter faces are stamped `{id}:HOLE:{key}`
/// with the hole loop's OWN stable identity ([`ProfileLoop::key`]), so the name
/// survives another hole being added or removed — the hole-wall sibling of the
/// per-loop cap naming (the old stamp counted holes positionally across regions,
/// so deleting one renumbered the rest). `segment`, when the feature cuts this
/// region once PER PATH SEGMENT (the multi-segment sweep), keys each cut's walls
/// by the segment that made them — otherwise adjacent portions' channel walls
/// would collide on one name and fall back to a positional `[n]`.
pub fn subtract_region_holes(
    mut body: BrepSolid,
    profile: &SketchProfile,
    region: &[crate::feature_pipeline::ProfileLoop],
    feature: &str,
    id: &str,
    segment: Option<&str>,
    build: &mut dyn FnMut(usize, usize) -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, FeatureRefusal> {
    for group in hole_nesting(profile, region)? {
        let key = hole_key(&region[group.index], group.index);
        // The cutter's and the cut's refusals keep their class through the
        // feature's wrap.
        let cutter = hole_cutter(region, &group, id, segment, build).map_err(|error| {
            error.with_message(|error| format!("{feature}: hole {key} cut failed: {error}"))
        })?;
        body = subtract_solid(body, cutter).map_err(|error| {
            error.with_message(|error| format!("{feature}: hole {key} cut failed: {error}"))
        })?;
    }
    Ok(body)
}

/// A hole loop's naming key: its own stable loop identity, else its POSITION —
/// the pre-existing spelling, kept for a profile whose loops have no identity to
/// key on (a FACE profile, a hand-built profile), so their names never move. A
/// hole of one closed curve has one wall, marked as [`WallNames::rim`] marks an
/// outer one.
pub fn hole_key(hole: &crate::feature_pipeline::ProfileLoop, index: usize) -> String {
    let key = hole.key().unwrap_or_else(|| index.to_string());
    if hole.curves.len() == 1 {
        format!("{key}:{}", WallNames::RIM)
    } else {
        key
    }
}

/// The name of the wall curve `index` of the outer loop `outer` sweeps:
/// [`WallNames::wall`], or [`WallNames::rim`] for a loop of one closed curve.
pub fn outer_wall_name(tag: &str, outer: &crate::feature_pipeline::ProfileLoop, index: usize) -> String {
    let edge = outer.edge_names.get(index).cloned().flatten().unwrap_or_else(|| "EDGE".to_string());
    if outer.curves.len() == 1 {
        WallNames::rim(tag, &edge)
    } else {
        WallNames::wall(tag, &edge)
    }
}

/// Build one hole group's CUTTER: the loop's swept solid minus each child's
/// cutter. A loop `build` cannot sweep is its refusal: no hole is skipped.
fn hole_cutter(
    region: &[crate::feature_pipeline::ProfileLoop],
    group: &HoleGroup,
    id: &str,
    segment: Option<&str>,
    build: &mut dyn FnMut(usize, usize) -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    let mut cutter = build(group.index, group.depth)?;
    name_hole_cutter_faces(
        &mut cutter,
        id,
        &hole_key(&region[group.index], group.index),
        segment,
    );
    for child in &group.children {
        let child_cutter = hole_cutter(region, child, id, segment, build)?;
        cutter = subtract_solid(cutter, child_cutter).map_err(|error| {
            error.with_message(|error| {
                format!("island {} carve from hole {} failed: {error}", child.index, group.index)
            })
        })?;
    }
    Ok(cutter)
}

// ===========================================================================
// Face frame — a sketch/plane FRAME from a resident BREP face (planar-only)
// ===========================================================================

/// A resolved "plane-like" reference — a solid FACE or a datum/construction PLANE
/// frame. THE shared resolution for a `["FACE","PLANE"]` reference: a datum plane
/// (from a `D`/`P` feature — both emit a scene [`Frame`]) and a planar face are
/// the same underlying object here, so every consumer (mirror, split, pattern,
/// plane) treats them identically instead of hand-rolling the two-table lookup.
/// That duplication was the source of the "picking a datum plane does nothing"
/// bug class — a new consumer just calls [`resolve_plane_reference`].
pub enum PlaneLikeRef {
    /// A solid face — its `(handle, face_id)`.
    Face(FaceRef),
    /// A datum / construction plane — its scene frame.
    Frame(Frame),
}

impl PlaneLikeRef {
    /// The reference's plane as `(point, unit outward normal)`. A datum PLANE is
    /// its frame's `(origin, z-axis)`; a FACE is its midpoint tangent plane
    /// ([`face_point_normal`], valid for any face — a curved face yields the
    /// midpoint tangent, matching the pre-refactor mirror/split behaviour).
    pub fn point_normal(&self) -> Result<(Vec3, Vec3), String> {
        match self {
            PlaneLikeRef::Frame(frame) => Ok((frame.origin, frame.z_axis)),
            PlaneLikeRef::Face(face) => face_point_normal(*face),
        }
    }

    /// The reference's full plane BASIS (origin + in-plane axes + normal). A datum
    /// PLANE is its frame directly; a FACE is [`face_frame`] (planar faces only).
    pub fn frame(&self) -> Result<Frame, String> {
        match self {
            PlaneLikeRef::Frame(frame) => Ok(*frame),
            PlaneLikeRef::Face(face) => face_frame(*face),
        }
    }
}

/// Resolve a `["FACE","PLANE"]` reference name against the live scene-map: a solid
/// FACE first, else a datum / construction PLANE frame. The two name tables are
/// disjoint, so the order is irrelevant. `None` = unresolved (the caller records
/// it as an `unresolved` entry, contract rule 1 — never a no-op-with-no-signal).
pub fn resolve_plane_reference(ctx: &FeatureContext, name: &str) -> Option<PlaneLikeRef> {
    if let Some(face) = ctx.scene.resolve_face(name) {
        return Some(PlaneLikeRef::Face(face));
    }
    ctx.scene.resolve_frame(name).map(PlaneLikeRef::Frame)
}

/// A face's plane as `(point on it, unit outward normal)`: the surface value +
/// normal at its parameter-domain midpoint, oriented by `same_sense`. Works on
/// ANY face (a curved face yields its midpoint tangent plane). The shared version
/// of the `plane_from_face` helper mirror/split/pattern each carried privately.
pub fn face_point_normal(face: FaceRef) -> Result<(Vec3, Vec3), String> {
    crate::with_registered_solid_str(face.handle, |solid| {
        for shell in &solid.shells {
            for record in &shell.faces {
                if record.id != face.face_id {
                    continue;
                }
                let [u0, u1] = record.surface.domain_u()?;
                let [v0, v1] = record.surface.domain_v()?;
                let (um, vm) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
                let point = record.surface.evaluate(um, vm)?;
                let mut normal = record.surface.normal(um, vm)?;
                if !record.same_sense {
                    normal = normal.scale(-1.0);
                }
                return Ok((point, normal));
            }
        }
        Err(format!("face {} not found on solid", face.face_id))
    })
}

/// The world-space BOUNDARY SAMPLES of a face: five points along each
/// non-degenerate edge of each of its loops. This is the face EXTENT as this
/// kernel measures it — [`face_frame`]'s origin is the AABB centre of exactly
/// these points, and the assembly inference lane
/// ([`crate::feature_pipeline::assembly::infer`]) decides whether two faces
/// overlap by projecting them. Empty when every boundary edge is degenerate.
pub fn face_boundary_points(
    solid: &BrepSolid,
    record: &crate::FaceRecord,
) -> Result<Vec<Vec3>, String> {
    let mut points = Vec::new();
    for loop_record in &record.loops {
        for coedge in &loop_record.coedges {
            let Some(edge) = solid.edges.iter().find(|e| e.id == coedge.edge_id) else {
                continue;
            };
            if edge.degenerate {
                continue;
            }
            for step in 0..=4 {
                let t = edge.t0 + (edge.t1 - edge.t0) * (step as f64 / 4.0);
                points.push(edge.curve.evaluate(t)?);
            }
        }
    }
    Ok(points)
}

/// The AABB of a point cloud (`None` when empty).
pub fn bounds_of(points: &[Vec3]) -> Option<(Vec3, Vec3)> {
    let mut iter = points.iter();
    let first = *iter.next()?;
    let (mut min, mut max) = (first, first);
    for point in iter {
        min = Vec3::new(min.x.min(point.x), min.y.min(point.y), min.z.min(point.z));
        max = Vec3::new(max.x.max(point.x), max.y.max(point.y), max.z.max(point.z));
    }
    Some((min, max))
}

/// Compute a placement [`Frame`] from a resident face, for headless sketch/plane
/// resolution against a solid's face. Uses the face-basis convention:
/// the normal is the OUTWARD face normal (sense
/// respected); in-plane axes come from [`Frame::from_origin_normal`]; the origin is
/// the face boundary AABB center projected onto the plane. **Planar faces only** —
/// a curved face is not yet migrated (loud error, no-fallback).
pub fn face_frame(face: FaceRef) -> Result<Frame, String> {
    face_frame_for(face, false)
}

/// A sketch made before face maps on a full cylinder explicitly means
/// the tangent at the domain centre. It must keep its saved placement.
pub(super) fn sketch_face_frame(face: FaceRef) -> Result<Frame, String> {
    face_frame_for(face, true)
}

fn face_frame_for(face: FaceRef, sketch: bool) -> Result<Frame, String> {
    crate::with_registered_solid_str(face.handle, |solid| {
        let record = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|candidate| candidate.id == face.face_id)
            .ok_or_else(|| format!("face {} not found on solid", face.face_id))?;

        let [u0, u1] = record.surface.domain_u()?;
        let [v0, v1] = record.surface.domain_v()?;
        let (um, vm) = ((u0 + u1) * 0.5, (v0 + v1) * 0.5);

        // Planarity: the normal must be constant across the patch.
        let center_normal = record.surface.normal(um, vm)?;
        for (u, v) in [(u0, v0), (u1, v0), (u1, v1), (u0, v1)] {
            let normal = record.surface.normal(u, v)?;
            if normal.dot(center_normal).abs() < 1.0 - 1e-6 {
                return Err(
                    "sketch/plane on a non-planar face is not yet migrated to the Rust pipeline"
                        .into(),
                );
            }
        }
        if super::face_flatness::enabled()
            && !(sketch && super::face_flatness::tangent_cylinder(&record.surface))
            && super::face_flatness::curved(&record.surface, center_normal).unwrap_or(false)
        {
            return Err(format!("Face {} is curved and does not define a plane. Pick a planar face or datum, or use a mapped sketch.", face.face_id));
        }
        // Outward face normal (respect the face sense, like `getAverageNormal`).
        let normal = if record.same_sense {
            center_normal
        } else {
            center_normal.scale(-1.0)
        };

        // Boundary AABB center from the face loops' non-degenerate edges.
        let boundary = face_boundary_points(solid, record)?;
        let plane_point = record.surface.evaluate(um, vm)?;
        let center = match bounds_of(&boundary) {
            Some((min, max)) => min.add(max).scale(0.5),
            None => plane_point,
        };
        // Project the AABB center onto the plane so the origin lies exactly on it.
        let unit = normal.normalized()?;
        let signed = center.sub(plane_point).dot(unit);
        let origin = center.sub(unit.scale(signed));
        Frame::from_origin_normal(origin, normal)
    })
}

// ===========================================================================
// Multi-region profiles — union the per-region solids into ONE result
// ===========================================================================

/// UNION the per-region solids of a multi-region profile into ONE solid — the
/// established multi-region behavior (one solid per region, boolean-unioned). Folds with
/// `merge_coplanar_faces` (handle-registered operands, freed after each fold);
/// a single region passes through untouched, so single-region consumers are
/// byte-identical to the pre-region pipeline.
pub fn union_region_solids(solids: Vec<BrepSolid>) -> Result<BrepSolid, String> {
    union_solids_keeping(solids, &[])
}

/// [`union_region_solids`] that PINS the named faces out of the coplanar merge:
/// a face whose name contains one of `keep_unmerged` is never coalesced with a
/// mergeable neighbour.
///
/// The multi-segment sweep needs it. Two portions built from CONSECUTIVE path
/// segments meet at a shared cap, and their sidewalls are frequently coplanar
/// (always so for two collinear segments, and for the walls parallel to the plane
/// a turn happens in). Merging those fuses two portions' walls into one face
/// carrying ONE of the two names — so which of the two source segments a
/// downstream fillet still resolves to would depend on the boolean's internal
/// face order, and would move whenever the path is edited. Pinning keeps one wall
/// face per (path segment × profile edge), each named after both — the same call
/// sheet metal makes to keep a flange attachable to a specific outline segment.
pub fn union_solids_keeping(
    solids: Vec<BrepSolid>,
    keep_unmerged: &[String],
) -> Result<BrepSolid, String> {
    let mut iter = solids.into_iter();
    let mut current = iter
        .next()
        .ok_or("profile produced no region solids to union")?;
    let options = BooleanOptions {
        merge_coplanar_faces: true,
        keep_unmerged_name_substrs: keep_unmerged.to_vec(),
        ..BooleanOptions::default()
    };
    for next in iter {
        let a = crate::register_solid_value(current);
        let b = crate::register_solid_value(next);
        let unioned = crate::with_two_registered_solids(a, b, |left, right| {
            crate::boolean_operation(left, right, BooleanOperation::Union, &options)
        });
        crate::free_registered_solid(a);
        crate::free_registered_solid(b);
        current = unioned.map_err(|error| format!("region union failed: {error}"))?;
    }
    Ok(current)
}


/// Transform controls shared by primitive solid schemas.
pub(super) fn primitive_transform_schema() -> serde_json::Value {
    serde_json::json!({
        "type": "transform",
        "default_value": {
            "position": [
                0,
                0,
                0
            ],
            "rotationEuler": [
                0,
                0,
                0
            ],
            "scale": [
                1,
                1,
                1
            ]
        },
        "referenceSelectionFilter": [
            "FACE",
            "EDGE",
            "VERTEX",
            "PLANE",
            "DATUM"
        ],
        "referenceLabel": "Start Reference",
        "referencePlaceholder": "Select point, edge, or face…",
        "hint": "Select a start reference, then position, rotate, and scale the solid relative to it."
    })
}

/// Optional Boolean controls shared by solid-producing feature schemas.
pub(super) fn optional_boolean_schema() -> serde_json::Value {
    serde_json::json!({
        "type": "boolean_operation",
        "default_value": {
            "targets": [],
            "operation": "NONE",
            "mergeCoplanarFaces": true
        },
        "hint": "Optional boolean operation with selected solids"
    })
}






