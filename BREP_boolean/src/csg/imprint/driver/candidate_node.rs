//! A regular carrier pair can end in isolated contact at a trim vertex.
//! A rejected grazing hit alone does not locate a node. Require two
//! independent hits and verify the contact against the input topology.
use super::*;

type Hit = (Vec3, f64, u8, u64, f64, bool);

fn same(a: Vec3, b: Vec3) -> bool {
    [a.x, a.y, a.z] == [b.x, b.y, b.z]
}

// The old end is an uncommitted march station, not a vertex to merge.
// Extend only the last chord, keeping all interior stations. Never turn
// around at the contact or reach across an unresolved end interval.
fn extend(run: &[Vec3], from: Vec3, node: Vec3) -> Option<(usize, Vec3)> {
    let last = run.len().checked_sub(1)?;
    if last < 2 {
        return None;
    }
    let (idx, next) = match (same(run[0], from), same(run[last], from)) {
        (true, false) => (0, run[1]),
        (false, true) => (last, run[last - 1]),
        _ => return None,
    };
    let step = from.sub(next);
    let delta = node.sub(from);
    (delta.dot(step) > 0. && 2. * delta.length() < step.length()).then_some((idx, next))
}

pub(super) fn try_land(
    runs: &mut [Vec<Vec3>],
    first: TaggedFace<'_>,
    second: TaggedFace<'_>,
    relation: SurfacePairRelation,
    lists: &HashMap<FaceKey, Vec<&EdgeRecord>>,
    hits: &[Hit],
    inputs: [&BrepSolid; 2],
    builder: &mut ImprintBuilder<'_>,
) -> Option<()> {
    let [run] = runs else { return None };
    if run.len() < 3 || !hits.iter().any(|h| h.5) || !hits.iter().any(|h| !h.5) {
        return None;
    }
    let r = crate::imprint::loopback::working_resolution()?;
    let tol = builder.tolerance;
    let bar = r.min(tol);
    if !(r.is_finite() && tol.is_finite() && bar > 0.) {
        return None;
    }
    // The solver may thin a near-tangent branch. Use only its node and
    // incidences. A failed solve cannot change the original run or splits.
    let mut trial = run.clone();
    let landings = land_run_ends_on_tangent_node(&mut trial, first, second, lists, tol).ok()?;
    let &(_, _, _, from, node) = landings.first()?;
    let change = from.sub(node).length();
    if change <= bar || landings.len() != 3 || !change.is_finite() {
        return None;
    }
    let (index, next) = extend(run, from, node)?;
    // Exactly two edges end at one existing vertex. The other face has
    // one edge passing through it. The grazing hits are evidence only,
    // while the feet and both carriers must meet the tighter fit budget.
    let mut corner = None;
    let mut feet = Vec::with_capacity(3);
    let mut corner_hit = false;
    let mut through = None;
    for &(operand, id, t, start, end) in &landings {
        if !same(start, from) || !same(end, node) {
            return None;
        }
        let edge = *builder.edges.get(&(operand, id))?;
        let foot = edge.curve.evaluate(t).ok()?;
        if !(foot.sub(node).length() <= bar) {
            return None;
        }
        let witness = |limit| {
            hits.iter()
                .any(|h| h.2 == operand && h.3 == id && h.0.sub(node).length() <= limit)
        };
        // A.1 and A.3: the foot can belong to an end even when its
        // parameter has drifted by many ulps. Check the bounded curve
        // and its input vertex in space, rejecting ambiguous ownership.
        let solid = inputs.get(operand as usize)?;
        let mut endpoint = None;
        for (end_t, end_id) in [
            (edge.t0, edge.start_vertex_id),
            (edge.t1, edge.end_vertex_id),
        ] {
            let vertex = solid.vertices.iter().find(|v| v.id == end_id)?;
            if foot.sub(vertex.point).length() <= r {
                if endpoint.is_some()
                    || !(vertex.point.sub(node).length() <= bar)
                    || !(edge.curve.evaluate(end_t).ok()?.sub(vertex.point).length() <= bar)
                {
                    return None;
                }
                endpoint = Some(end_id);
            }
        }
        feet.push(foot);
        let Some(vertex) = endpoint else {
            if !(edge.t0.min(edge.t1) < t && t < edge.t0.max(edge.t1))
                || !witness(bar)
                || through.replace((operand, id, t, foot)).is_some()
            {
                return None;
            }
            continue;
        };
        corner_hit |= witness(r);
        if corner
            .replace((operand, vertex))
            .is_some_and(|old| old != (operand, vertex))
        {
            return None;
        }
    }
    let (owner, vertex) = corner?;
    let (operand, id, t, foot) = through?;
    if owner == operand || !corner_hit {
        return None;
    }
    // Rule A. Only one original vertex may own the contact. The
    // opposite edge gains a split and no input vertex is moved.
    let anchor = inputs[owner as usize]
        .vertices
        .iter()
        .find(|v| v.id == vertex)?
        .point;
    let radius = feet
        .iter()
        .map(|p| p.sub(anchor).length())
        .fold(node.sub(anchor).length(), f64::max);
    if !(radius <= bar) {
        return None;
    }
    // A.2: stay clear of every other source vertex and every distinct
    // trim crossing. The isolating solve returned exactly three incident
    // edges within 10*tol of the node. It must cover at least 3*bar
    // (node to anchor plus 2*radius) to exclude a fourth edge here.
    // Also check splits on the three incident edges.
    for (side, solid) in inputs.iter().enumerate() {
        for v in &solid.vertices {
            if (side as u8, v.id) != (owner, vertex)
                && !(v.point.sub(anchor).length() > 2. * change.max(radius))
            {
                return None;
            }
        }
    }
    for &(side, edge_id, _, _, _) in &landings {
        let edge = *builder.edges.get(&(side, edge_id))?;
        for &split in builder
            .edge_splits
            .get(&(side, edge_id))
            .into_iter()
            .flatten()
        {
            let crossing = edge.curve.evaluate(split).ok()?;
            if !same(crossing, anchor) && !(crossing.sub(anchor).length() > 2. * radius) {
                return None;
            }
        }
    }
    for face in [first, second] {
        if !(project_point_to_surface(&face.face.surface, node)
            .ok()?
            .distance
            <= bar)
        {
            return None;
        }
    }
    if !landing_segment_within(&first.face.surface, &second.face.surface, next, node, bar) {
        return None;
    }
    // Stage the one interior split. If ordinary split suppression would
    // leave no matching parameter, discard the proposed landing too.
    let edge = *builder.edges.get(&(operand, id))?;
    let mut parameters = builder
        .edge_splits
        .get(&(operand, id))
        .cloned()
        .unwrap_or_default();
    let cap = builder.feature_scale.cap(foot, assembler_weld(tol));
    push_edge_split(&mut parameters, edge, t, tol, cap).ok()?;
    if !parameters.iter().any(|&p| {
        edge.curve
            .evaluate(p)
            .is_ok_and(|q| q.sub(node).length() <= bar)
    }) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("candidate node {}:{}x{}:{} relation={relation:?} radius={radius:e} from={from:?} to={node:?} move={change:e} r={r:e} vertex={owner}:{vertex} split={operand}:{id} t={t:e}",first.operand,first.face.id,second.operand,second.face.id);
    }
    builder.edge_splits.insert((operand, id), parameters);
    run[index] = node;
    Some(())
}

