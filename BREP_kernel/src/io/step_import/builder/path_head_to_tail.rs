//! Delay this check until after vertex welding and the seam, plane and
//! edge repairs. Different STEP VERTEX_POINT references alone prove nothing.

use super::{PendingFace, SolidBuilder};

pub(super) fn check(builder: &SolidBuilder<'_>, faces: &[PendingFace]) -> Result<(), String> {
    if !crate::switch!("BREP_STEP_PATH_HEAD_TO_TAIL", true) || builder.open_shell {
        return Ok(());
    }
    for face in faces {
        // Multiple bounds can still be stitched into a wall. With one
        // ordinary bound, the remaining loop operations can rotate or
        // reverse it and add poles (two uses of the same vertex). None
        // can join a vertex incident on just one edge end. The validator
        // requires exact vertex identity at every join, including closure.
        let [(specs, _)] = face.bounds.as_slice() else {
            continue;
        };
        let endpoints = |&(id, forward): &(u64, bool)| {
            let edge = builder.edge_record(id);
            if forward {
                (edge.start_vertex_id, edge.end_vertex_id)
            } else {
                (edge.end_vertex_id, edge.start_vertex_id)
            }
        };
        let Some(last) = specs.last() else { continue };
        let mut tail = endpoints(last).1;
        let mut gaps = specs.iter().enumerate().filter_map(|(i, spec)| {
            let (start, end) = endpoints(spec);
            let previous = std::mem::replace(&mut tail, end);
            (previous != start).then_some((i, previous, start))
        });
        let Some((i, from, to)) = gaps.next() else {
            continue;
        };
        // Leave a single broken join or a possible pole to the full reader.
        // The missing-link pattern has multiple breaks in the same path.
        if gaps.next().is_none()
            || specs
                .iter()
                .any(|&(id, _)| builder.edge_record(id).degenerate)
        {
            continue;
        }
        let mut incidence = specs
            .iter()
            .map(endpoints)
            .flat_map(|(a, b)| [a, b])
            .filter(|&v| v == from);
        if incidence.nth(1).is_none() {
            let gap = builder
                .vertex_point(from)
                .sub(builder.vertex_point(to))
                .length();
            return Err(format!(
                "step_import: face #{} violates path_head_to_tail at use {} of {} (unpaired endpoint, gap {gap:.6e} mm)",
                face.face_ref, i+1, specs.len()
            ));
        }
    }
    Ok(())
}

