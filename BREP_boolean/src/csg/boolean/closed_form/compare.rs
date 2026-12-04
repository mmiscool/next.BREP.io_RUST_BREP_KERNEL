//! Check mode's comparison of a closed-form result with the pipeline's: the
//! two must be the same body up to numbering, order and how a curve or a
//! pcurve is parametrised.
use crate::topology::{BrepSolid, EdgeRecord, HashMap};
use crate::Vec3;

/// Every way the body `built` differs from the body `general`; empty where
/// they agree.
pub(super) fn body_differences(built: &BrepSolid, general: &BrepSolid) -> Vec<String> {
    let mut found = Vec::new();
    let scale = general.vertices.iter().map(|vertex| vertex.point.length()).fold(1.0, f64::max);
    let grain = 1e-6 * scale;
    let counts = |solid: &BrepSolid| {
        (
            solid.shells.len(),
            solid.shells.iter().map(|shell| shell.faces.len()).sum::<usize>(),
            solid.edges.iter().filter(|edge| !edge.degenerate).count(),
            solid.vertices.len(),
            solid.genus,
        )
    };
    if counts(built) != counts(general) {
        found.push(format!("shells/faces/edges/vertices/genus {:?} against the pipeline's {:?}", counts(built), counts(general)));
    }
    // Edges pair off by the points they join and their name, and then by
    // lying on one another: every sampled point of each within the grain of
    // the other's curve, however either is parametrised.
    let general_ends = edge_ends(general, grain);
    let built_ends = edge_ends(built, grain);
    let mut free: Vec<&EdgeRecord> = general.edges.iter().filter(|edge| !edge.degenerate).collect();
    let mut label: HashMap<u64, u64> = HashMap::default();
    for edge in built.edges.iter().filter(|edge| !edge.degenerate) {
        let mate = free.iter().position(|other| {
            built_ends.get(&edge.id) == general_ends.get(&other.id) && edge.name == other.name && lies_on(edge, other, grain) && lies_on(other, edge, grain)
        });
        match mate {
            Some(index) => {
                let other = free.swap_remove(index);
                label.insert(edge.id, other.id);
                // An edge the pipeline leaves as a piece of a longer curve
                // (a tool's seam between two rims) is one a later operation
                // may run on along that curve: the built edge's curve must
                // run on past as many of its ends.
                let (mine, theirs) = (ends_run_on(edge, grain), ends_run_on(other, grain));
                if mine < theirs {
                    found.push(format!(
                        "a built edge's curve runs on past {mine} of its ends, the pipeline's past {theirs}: {:?} {:?}",
                        built_ends.get(&edge.id),
                        edge.name
                    ));
                }
            }
            None => found.push(format!("a built edge the pipeline has not: {:?} {:?}", built_ends.get(&edge.id), edge.name)),
        }
    }
    for other in free {
        found.push(format!("a pipeline edge not built: {:?} {:?}", general_ends.get(&other.id), other.name));
    }
    // (A degenerate edge has no label on either side.)
    let same: HashMap<u64, u64> = general.edges.iter().filter(|edge| !edge.degenerate).map(|edge| (edge.id, edge.id)).collect();
    multiset("face", face_keys(built, &label), face_keys(general, &same), &mut found);
    match (crate::solid_mass_properties(built), crate::solid_mass_properties(general)) {
        (Ok(a), Ok(b)) => {
            if (a.volume - b.volume).abs() > 1e-9 * b.volume.abs().max(1e-300) {
                found.push(format!("volume {:.12e} against {:.12e}", a.volume, b.volume));
            }
            if (a.surface_area - b.surface_area).abs() > 1e-9 * b.surface_area.abs().max(1e-300) {
                found.push(format!("area {:.12e} against {:.12e}", a.surface_area, b.surface_area));
            }
        }
        (a, b) => {
            if a.is_ok() != b.is_ok() {
                found.push(format!("mass properties {:?} against {:?}", a.map(|m| m.volume), b.map(|m| m.volume)));
            }
        }
    }
    found
}

fn snapped(point: Vec3, grain: f64) -> [i64; 3] {
    [(point.x / grain).round() as i64, (point.y / grain).round() as i64, (point.z / grain).round() as i64]
}

/// Each edge's two end points, snapped, in either order.
fn edge_ends(solid: &BrepSolid, grain: f64) -> HashMap<u64, [[i64; 3]; 2]> {
    let points: HashMap<u64, Vec3> = solid.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    let end = |id: u64| points.get(&id).map(|point| snapped(*point, grain)).unwrap_or([i64::MAX; 3]);
    solid
        .edges
        .iter()
        .map(|edge| {
            let mut ends = [end(edge.start_vertex_id), end(edge.end_vertex_id)];
            ends.sort_unstable();
            (edge.id, ends)
        })
        .collect()
}

/// At how many of its two ends the curve of an open `edge` runs on past the
/// edge by more than `grain`.
fn ends_run_on(edge: &EdgeRecord, grain: f64) -> usize {
    if edge.start_vertex_id == edge.end_vertex_id {
        return 0;
    }
    let (knots, degree) = (&edge.curve.knots, edge.curve.degree);
    if knots.len() < 2 * degree + 2 {
        return 0;
    }
    let domain = [knots[degree], knots[knots.len() - 1 - degree]];
    let past = |end: f64, limit: f64| match (edge.curve.evaluate(end), edge.curve.evaluate(limit)) {
        (Ok(a), Ok(b)) => a.sub(b).length() > grain,
        _ => false,
    };
    let (low, high) = (edge.t0.min(edge.t1), edge.t0.max(edge.t1));
    usize::from(past(low, domain[0])) + usize::from(past(high, domain[1]))
}

/// Whether nine points along `edge` are each within `grain` of `other`'s
/// curve over its range (a coarse scan, then a golden-section descent).
fn lies_on(edge: &EdgeRecord, other: &EdgeRecord, grain: f64) -> bool {
    let distance = |point: Vec3, t: f64| other.curve.evaluate(t).map_or(f64::INFINITY, |on| on.sub(point).length());
    (0..=8).all(|step| {
        let Ok(point) = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * step as f64 / 8.0) else { return false };
        const SCAN: usize = 64;
        let at = |index: usize| other.t0 + (other.t1 - other.t0) * index as f64 / SCAN as f64;
        let best = (0..=SCAN).min_by(|a, b| distance(point, at(*a)).total_cmp(&distance(point, at(*b)))).unwrap_or(0);
        let (mut low, mut high) = (at(best.saturating_sub(1)), at((best + 1).min(SCAN)));
        for _ in 0..60 {
            let (a, b) = (low + (high - low) * 0.381_966, low + (high - low) * 0.618_034);
            if distance(point, a) < distance(point, b) { high = b } else { low = a }
        }
        distance(point, 0.5 * (low + high)) <= grain
    })
}

/// A face as its carrier kind, sense, name and loops, each loop the sorted
/// labels of its edges.
fn face_keys(solid: &BrepSolid, edges: &HashMap<u64, u64>) -> Vec<String> {
    solid
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| {
            let mut loops: Vec<Vec<u64>> = face
                .loops
                .iter()
                .map(|ring| {
                    let mut labels: Vec<u64> = ring.coedges.iter().map(|coedge| edges.get(&coedge.edge_id).copied().unwrap_or(0)).collect();
                    labels.sort_unstable();
                    labels
                })
                .collect();
            loops.sort_unstable();
            format!("{} sense={} name={:?} loops={:?}", super::carrier_kind(&face.surface), face.same_sense, face.name, loops)
        })
        .collect()
}

fn multiset(what: &str, mut built: Vec<String>, mut general: Vec<String>, found: &mut Vec<String>) {
    built.sort_unstable();
    general.sort_unstable();
    if built == general {
        return;
    }
    let only = |a: &[String], b: &[String]| a.iter().find(|key| b.binary_search(key).is_err()).cloned();
    if let Some(key) = only(&built, &general) {
        found.push(format!("a built {what} the pipeline has not: {key}"));
    }
    if let Some(key) = only(&general, &built) {
        found.push(format!("a pipeline {what} not built: {key}"));
    }
    if built.len() != general.len() {
        found.push(format!("{} {what}s against {}", built.len(), general.len()));
    }
}
