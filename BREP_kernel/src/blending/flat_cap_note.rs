//! A note where the blend on a selected edge ends in a flat cap beside the
//! blend on another selected edge.
//!
//! A flat cap is right where a blend stops and nothing beside it was picked.
//! Beside another selected blend it is what a composition left standing, and
//! the body is valid, so nothing else says so. This only reads the result: it
//! changes no shape and refuses nothing, and it does not say why the cap is
//! there.
use crate::BrepSolid;
use std::collections::HashMap;

/// What a face of the result is to the blend: the wall on a selected edge, or
/// a flat cap of that wall. A runout, a corner and a face the body had before
/// carry other names and are neither.
#[derive(Clone, Copy, PartialEq)]
enum Role {
    Wall(usize),
    Cap(usize),
}

/// The counters a split or a repeated name gets: `_2`, `[0]`, in any number.
fn only_counters(mut rest: &str) -> bool {
    let digits = |text: &str| text.len() - text.trim_start_matches(|c: char| c.is_ascii_digit()).len();
    while !rest.is_empty() {
        let (inner, closing) = match (rest.strip_prefix('_'), rest.strip_prefix('[')) {
            (Some(inner), _) => (inner, ""),
            (_, Some(inner)) => (inner, "]"),
            _ => return false,
        };
        let count = digits(inner);
        let Some(after) = inner[count..].strip_prefix(closing).filter(|_| count > 0) else { return false };
        rest = after;
    }
    true
}

/// The role of the face called `name`: the wall or cap it spells exactly, else the only one it is
/// a counted copy of. A name two selected edges could have given is neither.
fn role(name: &str, walls: &[String]) -> Option<Role> {
    let fits: Vec<(Role, bool)> = walls
        .iter()
        .enumerate()
        .filter_map(|(index, wall)| {
            let rest = name.strip_prefix(wall.as_str())?;
            let (role, counters) = match rest.strip_prefix(":CAP") {
                Some(counters) => (Role::Cap(index), counters),
                None => (Role::Wall(index), rest),
            };
            only_counters(counters).then_some((role, counters.is_empty()))
        })
        .collect();
    let exact: Vec<Role> = fits.iter().filter(|(_, exact)| *exact).map(|(role, _)| *role).collect();
    match (exact.as_slice(), fits.as_slice()) {
        ([role], _) | ([], [(role, _)]) => Some(*role),
        _ => None,
    }
}

/// The pairs `(edge, beside)` of selected edges, as places in the selection:
/// the blend on `edge` ends in a flat cap, one no face of `before` gave its name, and that cap
/// shares an edge with the wall on `beside`, or with a cap of it where the two
/// selected edges met in a corner of `before`.
pub(crate) fn flat_caps_beside(before: &BrepSolid, after: &BrepSolid, edge_ids: &[u64], walls: &[String]) -> Vec<(usize, usize)> {
    // A blend may give a face the body had a new counter: the whole family of its name is old.
    let had: Vec<Role> = before.shells.iter().flat_map(|shell| &shell.faces).filter_map(|face| role(face.name.as_deref()?, walls)).collect();
    let ends: HashMap<u64, [u64; 2]> = before.edges.iter().map(|edge| (edge.id, [edge.start_vertex_id, edge.end_vertex_id])).collect();
    let met = |a: usize, b: usize| match (edge_ids.get(a).and_then(|id| ends.get(id)), edge_ids.get(b).and_then(|id| ends.get(id))) {
        (Some(a), Some(b)) => a.iter().any(|end| b.contains(end)),
        _ => false,
    };
    let mut around: HashMap<u64, Vec<Role>> = HashMap::new();
    for face in after.shells.iter().flat_map(|shell| &shell.faces) {
        let Some(role) = face.name.as_deref().and_then(|name| role(name, walls)).filter(|role| !had.contains(role)) else { continue };
        if matches!(role, Role::Cap(_)) && !matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. })) {
            continue;
        }
        for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
            around.entry(coedge.edge_id).or_default().push(role);
        }
    }
    let mut pairs = Vec::new();
    for roles in around.values() {
        for cap in roles {
            let Role::Cap(edge) = *cap else { continue };
            for other in roles {
                match *other {
                    Role::Wall(beside) if beside != edge => pairs.push((edge, beside)),
                    Role::Cap(beside) if beside != edge && met(edge, beside) => pairs.push((edge, beside)),
                    _ => {}
                }
            }
        }
    }
    pairs.sort_unstable();
    pairs.dedup();
    pairs
}

/// The capped edges a note names, each with one edge beside it; past them it counts.
const SHOWN: usize = 4;

/// The note for those pairs (sorted), one line for the whole feature, or none.
pub(crate) fn note(feature: &str, blend: &str, pairs: &[(usize, usize)], edge_names: &[String]) -> Option<String> {
    let places: Vec<&[(usize, usize)]> = pairs.chunk_by(|a, b| a.0 == b.0).collect();
    let mut shown = Vec::new();
    for place in places.iter().take(SHOWN) {
        let (edge, beside) = place[0];
        let more = match place.len() - 1 {
            0 => String::new(),
            rest => format!(" and {rest} more"),
        };
        shown.push(format!("on `{}` beside `{}`{more}", edge_names.get(edge)?, edge_names.get(beside)?));
    }
    let more = match places.len().saturating_sub(SHOWN) {
        0 => String::new(),
        1 => "; and on 1 more edge".to_string(),
        rest => format!("; and on {rest} more edges"),
    };
    (!shown.is_empty()).then(|| format!("{feature}: the {blend} ends in a flat spot next to another selected edge: {}{more}", shown.join("; ")))
}

