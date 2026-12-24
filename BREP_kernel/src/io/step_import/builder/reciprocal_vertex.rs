//! A split edge can have two names for its shared vertex. Require the two
//! opposite uses to identify the same break, in the file and after topology repair. Do this before fitting creates
//! a point edge at each end of the gap to close the parameter loops.
//! Nothing here broadens the importer's ordinary coordinate weld.

use super::{HashMap, PendingFace, Resolver, SolidBuilder, Value, IMPORT_IDENTITY_TOLERANCE};

pub(super) fn repair(builder: &mut SolidBuilder<'_>, faces: &[PendingFace]) {
    if !crate::switch!("BREP_STEP_RECIPROCAL_VERTEX", true)
        || builder.open_shell
        || brep_geometry::env_read::var("BREP_STEP_NO_WELD").is_ok()
    {
        return;
    }
    let Some([a, b]) = reciprocal_break(builder, faces) else {
        return;
    };
    let resolver = builder.resolver;
    if written_breaks(resolver, &builder.vertex_of_ref, a, b).is_none() {
        return;
    }
    // A loose declaration in another representation must never override
    // a finer one. Without a stated length uncertainty there is no repair.
    let Some(precision) = super::stated_precisions_mm(resolver.entities)
        .first()
        .copied()
    else {
        return;
    };
    let point = |id| {
        builder
            .vertices
            .iter()
            .find(|v| v.id == id)
            .map(|v| v.point)
    };
    let (Some(p), Some(q)) = (point(a), point(b)) else {
        return;
    };
    let gap = p.sub(q).length();
    if !(gap > IMPORT_IDENTITY_TOLERANCE && gap <= precision && gap <= crate::VERTEX_MATCH_FLOOR) {
        return;
    }

    // One loose end on each side. A connecting sliver or a third edge
    // makes this a different topology. Each original end must be seated,
    // and the break must be small compared with both local spans.
    // Limit the separation to less than 0.1% of either adjacent chord,
    // even for a file declaring very loose precision.
    const MAX_GAP_FRACTION: f64 = 1e-3;
    let mut counts = [0, 0];
    for e in &builder.edges {
        for (id, other, t) in [
            (e.start_vertex_id, e.end_vertex_id, e.t0),
            (e.end_vertex_id, e.start_vertex_id, e.t1),
        ] {
            let Some(i) = [a, b].iter().position(|&v| v == id) else {
                continue;
            };
            counts[i] += 1;
            let Some(far) = point(other) else { return };
            let Ok(end) = e.curve.evaluate(t) else { return };
            if e.degenerate
                || !(end.sub([p, q][i]).length() <= IMPORT_IDENTITY_TOLERANCE
                    && gap < MAX_GAP_FRACTION * end.sub(far).length())
            {
                return;
            }
        }
    }
    if counts != [1, 1]
        || builder.vertices.iter().any(|v| {
            v.id != a
                && v.id != b
                && (p.sub(v.point).length() <= 2. * gap || q.sub(v.point).length() <= 2. * gap)
        })
    {
        return;
    }

    // The midpoint minimizes the larger of the two displacements. Leave
    // curves and parameter intervals unchanged for the normal validator.
    let (keep, drop) = (a.min(b), a.max(b));
    let (Some(&i), Some(&j)) = (
        builder.vertex_index.get(&keep),
        builder.vertex_index.get(&drop),
    ) else {
        return;
    };
    builder.vertices[i].point = p.add(q.sub(p).scale(0.5));
    for e in &mut builder.edges {
        for id in [&mut e.start_vertex_id, &mut e.end_vertex_id] {
            if *id == drop {
                *id = keep;
            }
        }
    }
    for id in builder.vertex_of_ref.values_mut() {
        if *id == drop {
            *id = keep;
        }
    }
    builder.vertices.remove(j);
    builder.vertex_index.remove(&drop);
    for (k, v) in builder.vertices.iter().enumerate().skip(j) {
        builder.vertex_index.insert(v.id, k);
    }
}

fn reciprocal_break(builder: &SolidBuilder<'_>, faces: &[PendingFace]) -> Option<[u64; 2]> {
    let ends = |&(id, forward): &(u64, bool)| {
        let e = builder.edge_record(id);
        if forward {
            (e.start_vertex_id, e.end_vertex_id)
        } else {
            (e.end_vertex_id, e.start_vertex_id)
        }
    };
    let mut first = None;
    let mut pair = None;
    for face in faces {
        for (uses, _) in &face.bounds {
            let mut previous = uses.last()?;
            let mut tail = ends(previous).1;
            for current in uses {
                let (start, end) = ends(current);
                if tail != start {
                    if let Some((other, left, right, a, b)) = first {
                        if pair.is_some()
                            || other == face.face_ref
                            || (current.0, previous.0, start, tail) != (left, right, a, b)
                        {
                            return None;
                        }
                        pair = Some([a, b]);
                    } else {
                        first = Some((face.face_ref, previous.0, current.0, tail, start));
                    }
                }
                previous = current;
                tail = end;
            }
        }
    }
    pair
}

// Only inspect the original references for a body already proven open.
// Never turn a break introduced by a later repair into a new weld.
fn written_breaks(r: &Resolver<'_>, vertices: &HashMap<usize, u64>, a: u64, b: u64) -> Option<()> {
    let ends = |oe: &Value| {
        let oriented = r.get(oe.as_ref_id().ok()?).ok()?.find("ORIENTED_EDGE")?;
        let edge = r
            .get(oriented.get(3)?.as_ref_id().ok()?)
            .ok()?
            .find("EDGE_CURVE")?;
        let from = edge.get(1)?.as_ref_id().ok()?;
        let to = edge.get(2)?.as_ref_id().ok()?;
        Some(if oriented.get(4)?.enum_is("F") {
            (to, from)
        } else {
            (from, to)
        })
    };
    let mut first = None;
    let mut paired = false;
    for (&id, entity) in r.entities {
        let Some(args) = entity.find("EDGE_LOOP") else {
            continue;
        };
        let uses = args.get(1)?.as_list().ok()?;
        let mut tail = ends(uses.last()?)?.1;
        for oe in uses {
            let (start, end) = ends(oe)?;
            if tail != start {
                if let Some((other, x, y)) = first {
                    if paired || other == id || (x, y) != (start, tail) {
                        return None;
                    }
                    paired = true;
                } else {
                    let ids = (*vertices.get(&tail)?, *vertices.get(&start)?);
                    if ids != (a, b) && ids != (b, a) {
                        return None;
                    }
                    first = Some((id, tail, start));
                }
            }
            tail = end;
        }
    }
    paired.then_some(())
}

