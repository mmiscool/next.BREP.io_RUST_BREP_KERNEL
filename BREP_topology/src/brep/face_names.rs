//! Edge and face names derived from the faces that meet them.

use crate::topology::*;
use crate::*;


/// Collect up to two distinct face names per edge, preserving first encounter order.
pub fn collect_edge_face_names(
    solid: &BrepSolid,
) -> (std::collections::HashMap<u64, Vec<String>>, Vec<u64>) {
    use std::collections::HashMap;
    let mut edge_faces: HashMap<u64, Vec<String>> = HashMap::new();
    let mut encounter_order: Vec<u64> = Vec::new();
    for shell in &solid.shells {
        for face in &shell.faces {
            let face_name = face.name.clone().unwrap_or_default();
            for loop_record in &face.loops {
                for coedge in &loop_record.coedges {
                    let entry = edge_faces.entry(coedge.edge_id).or_insert_with(|| {
                        encounter_order.push(coedge.edge_id);
                        Vec::new()
                    });
                    if entry.len() < 2 && !entry.contains(&face_name) {
                        entry.push(face_name.clone());
                    }
                }
            }
        }
    }
    (edge_faces, encounter_order)
}

/// Name every edge of the body `{faceA}|{faceB}[n]`: the sorted names of the
/// two faces that meet there, and a number within that pair in shell, face,
/// loop and coedge order. An edge one face alone borders is `{face}|BOUNDARY[n]`.
///
/// The names follow from the finished body and its face names alone. Whatever
/// an edge was called before is dropped, so a body built twice, or by another
/// road, has the same names. A degenerate edge (a pole, a cone's tip) is a
/// point and has no name.
pub fn stamp_derived_edge_names(solid: &mut BrepSolid) {
    use std::collections::HashMap;
    let (edge_faces, encounter_order) = collect_edge_face_names(solid);
    let mut index_of: HashMap<u64, usize> = HashMap::with_capacity(solid.edges.len());
    for (index, edge) in solid.edges.iter_mut().enumerate() {
        edge.name = None;
        index_of.entry(edge.id).or_insert(index);
    }
    let mut base_counts: HashMap<String, usize> = HashMap::new();
    for edge_id in encounter_order {
        let Some(edge) = index_of.get(&edge_id).map(|index| &mut solid.edges[*index]) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let mut faces: Vec<&str> = edge_faces
            .get(&edge_id)
            .map(|list| list.iter().map(String::as_str).filter(|name| !name.is_empty()).collect())
            .unwrap_or_default();
        faces.sort_unstable();
        let base = match faces[..] {
            [a, b, ..] => format!("{a}|{b}"),
            [only] => format!("{only}|BOUNDARY"),
            [] => "Solid|BOUNDARY".to_string(),
        };
        let index = base_counts.entry(base.clone()).or_insert(0);
        edge.name = Some(format!("{base}[{index}]"));
        *index += 1;
    }
}

/// The pair of faces an edge's name `{faceA}|{faceB}[n]` stands on, without the
/// number; `None` for a name that is not of that form.
pub fn edge_name_pair(name: &str) -> Option<&str> {
    let (pair, number) = name.strip_suffix(']')?.rsplit_once('[')?;
    (pair.contains('|') && !number.is_empty() && number.bytes().all(|byte| byte.is_ascii_digit())).then_some(pair)
}

/// Disambiguate duplicate face names with `[n]` in shell/face encounter order.
/// Unique names stay unchanged, and no number makes a name another face has:
/// `A, A, A[0]` becomes `A[1], A[2], A[0]`. Run before
/// [`stamp_derived_edge_names`] so edge names embed the final face names and
/// scene lookups remain unambiguous.
pub fn ensure_unique_face_names(solid: &mut BrepSolid) {
    use std::collections::{HashMap, HashSet};
    let mut counts: HashMap<String, usize> = HashMap::new();
    for shell in &solid.shells {
        for face in &shell.faces {
            if let Some(name) = &face.name {
                *counts.entry(name.clone()).or_insert(0) += 1;
            }
        }
    }
    let mut taken: HashSet<String> = counts.keys().cloned().collect();
    let mut running: HashMap<String, usize> = HashMap::new();
    for shell in &mut solid.shells {
        for face in &mut shell.faces {
            let Some(name) = face.name.clone() else { continue };
            if counts.get(&name).copied().unwrap_or(0) > 1 {
                let index = running.entry(name.clone()).or_insert(0);
                face.name = Some(loop {
                    let candidate = format!("{name}[{index}]");
                    *index += 1;
                    if taken.insert(candidate.clone()) {
                        break candidate;
                    }
                });
            }
        }
    }
}
