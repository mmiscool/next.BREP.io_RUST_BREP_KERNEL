//! A four-face corner can hide two distinct triple intersections. The
//! ordinary tangency weld coalesces their three unfinished ends, leaving
//! a point off its carriers. Recover one edge only when the two leaves
//! identify opposite shared faces and the resulting trims all agree.
use brep_geometry::make_line;
use brep_topology::topology::{
    BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, ShellRecord, Vec3, VertexRecord,
};
mod fit;
use fit::{refit, snap, verify};

use std::collections::{BTreeMap, BTreeSet};
type Key = u64;
#[derive(Clone, Copy)]
struct Gap<'a> {
    face: &'a FaceRecord,
    central: Key,
    leaf: Key,
    outside: Key,
    enters: bool,
}

fn gaps<'a>(edges: &[EdgeRecord], shells: &'a [ShellRecord]) -> BTreeMap<Key, Vec<Gap<'a>>> {
    let by_id: BTreeMap<_, _> = edges.iter().map(|e| (e.id, e)).collect();
    let mut out = BTreeMap::<Key, Vec<Gap>>::new();
    for f in shells.iter().flat_map(|s| &s.faces) {
        for l in &f.loops {
            for (a, b) in l.coedges.iter().zip(l.coedges.iter().cycle().skip(1)) {
                let Some(x) = by_id.get(&a.edge_id) else {
                    continue;
                };
                let Some(y) = by_id.get(&b.edge_id) else {
                    continue;
                };
                let end = ends(x, a.forward)[1];
                let start = ends(y, b.forward)[0];
                if end == start || x.degenerate || y.degenerate {
                    continue;
                }
                out.entry(end).or_default().push(Gap {
                    face: f,
                    central: x.id,
                    leaf: start,
                    outside: y.id,
                    enters: true,
                });
                out.entry(start).or_default().push(Gap {
                    face: f,
                    central: y.id,
                    leaf: end,
                    outside: x.id,
                    enters: false,
                });
            }
        }
    }
    out
}
fn candidate(
    vertices: &[VertexRecord],
    edges: &[EdgeRecord],
    mid: u64,
    g: &[Gap],
    r: f64,
    tol: f64,
) -> Option<Fan> {
    if g.len() != 4 {
        return None;
    }
    if g.iter()
        .map(|gap| gap.face.id)
        .collect::<BTreeSet<_>>()
        .len()
        != 4
    {
        return None;
    }
    // In cyclic face order A and B see the first leaf, C and D the
    // second. A/D and B/C each share a central edge at the open end.
    let [a, b, c, d] = [
        g[0],
        *g.iter().find(|x| {
            x.central != g[0].central && x.leaf == g[0].leaf && x.outside == g[0].outside
        })?,
        *g.iter()
            .find(|x| x.central != g[0].central && x.leaf != g[0].leaf)?,
        *g.iter()
            .find(|x| x.central == g[0].central && x.leaf != g[0].leaf)?,
    ];
    if b.central != c.central
        || c.leaf != d.leaf
        || c.outside != d.outside
        || a.enters == b.enters
        || a.enters != c.enters
        || a.enters == d.enters
    {
        return None;
    }
    if BTreeSet::from([a.central, b.central, a.outside, c.outside]).len() != 4 {
        return None;
    }
    let degree = |idx| {
        edges
            .iter()
            .filter(|e| e.start_vertex_id == idx || e.end_vertex_id == idx)
            .count()
    };
    if degree(mid) != 2 || degree(a.leaf) != 1 || degree(c.leaf) != 1 {
        return None;
    }
    let point = |v| vertices.iter().find(|p| p.id == v).map(|q| q.point);
    let m = point(mid)?;
    let x = point(a.leaf)?;
    let y = point(c.leaf)?;
    let len = x.sub(y).length();
    if !len.is_finite() {
        return None;
    }
    // Rule C. Restore only a section that must survive at the source
    // resolution. A third point near this span is not evidence of a weld.
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "short section: candidate length={len:e} r={r:e} ratio={:e}",
            len / r
        );
    }
    if len < 10. * r {
        return None;
    }
    if !(len > tol && m.sub(x).length().max(m.sub(y).length()) <= len) {
        return None;
    }
    let dist = |fg: Gap, p: Vec3| {
        brep_geometry::project_point_to_surface(&fg.face.surface, p)
            .ok()
            .map(|r| r.distance)
            .unwrap_or(f64::INFINITY)
    };
    let gx = [a, b, c, d].map(|q| dist(q, x));
    let gy = [a, b, c, d].map(|q| dist(q, y));
    // Each leaf fits both of its own faces and exactly one of the other two.
    // The two shared surfaces must be opposite in the fan.
    if ![gx[0], gx[1], gy[2], gy[3]].iter().all(|&v| v <= tol)
        || !gx.iter().chain(&gy).all(|v| v.is_finite())
    {
        return None;
    }
    let [a, b, c, d] = if gy[0] <= tol && gx[2] <= tol && gy[1] > tol && gx[3] > tol {
        [a, b, c, d]
    } else if gy[1] <= tol && gx[3] <= tol && gy[0] > tol && gx[2] > tol {
        [b, a, d, c]
    } else {
        return None;
    };
    let max_middle = [a, b, c, d]
        .map(|q| dist(q, m))
        .into_iter()
        .fold(0., f64::max);
    if !max_middle.is_finite() || max_middle <= tol {
        return None;
    }
    // The straight section and both new trims are checked together
    // after fitting, on all incident carriers in the original frame.
    Some(Fan {
        mid,
        x: a.leaf,
        y: c.leaf,
        ad: a.central,
        bc: b.central,
        ab: a.outside,
        cd: c.outside,
        faces: [a, b, c, d].map(|q| q.face.id),
    })
}
struct Fan {
    mid: Key,
    x: Key,
    y: Key,
    ad: Key,
    bc: Key,
    ab: Key,
    cd: Key,
    faces: [Key; 4],
}

fn point(vs: &[VertexRecord], id: Key) -> Option<Vec3> {
    vs.iter().find(|v| v.id == id).map(|v| v.point)
}

fn ends(e: &EdgeRecord, forward: bool) -> [Key; 2] {
    if forward {
        [e.start_vertex_id, e.end_vertex_id]
    } else {
        [e.end_vertex_id, e.start_vertex_id]
    }
}
// Undo the collapse only when all four incident edges inherited the same endpoint.
fn restore(
    fan: &Fan,
    vs: &[VertexRecord],
    es: &[EdgeRecord],
    base: &BrepSolid,
    section: Key,
    mut next: Key,
    tol: f64,
) -> Option<BrepSolid> {
    let before = [fan.mid, fan.x, fan.y];
    let kept: Vec<_> = base
        .vertices
        .iter()
        .filter(|v| before.contains(&v.id))
        .collect();
    if kept.len() != 1 || base.shells.len() != 1 || !(tol.is_finite() && tol > 0.) {
        return None;
    }
    let winner = kept[0].id;
    let mut trial = base.clone();
    trial.vertices.retain(|v| v.id != winner);
    trial.vertices.extend(
        vs.iter()
            .filter(|v| v.id == fan.x || v.id == fan.y)
            .cloned(),
    );
    if trial.vertices.len() != base.vertices.len() + 1 {
        return None;
    }
    let x = point(vs, fan.x)?;
    let y = point(vs, fan.y)?;
    let mut incident = BTreeSet::new();
    for edge in &mut trial.edges {
        if edge.id == section {
            return None;
        }
        if !ends(edge, true).contains(&winner) {
            continue;
        }
        if ![fan.ad, fan.bc, fan.ab, fan.cd].contains(&edge.id) || !incident.insert(edge.id) {
            return None;
        }
        let source = es.iter().find(|e| e.id == edge.id)?;
        if ends(source, true).map(|k| if before.contains(&k) { winner } else { k })
            != ends(edge, true)
        {
            return None;
        }
        *edge = source.clone();
        if edge.id == fan.ad {
            snap(edge, fan.mid, fan.y, y)?
        }
        if edge.id == fan.bc {
            snap(edge, fan.mid, fan.x, x)?
        }
    }
    if incident.len() != 4 {
        return None;
    }
    trial.edges.push(EdgeRecord {
        id: section,
        curve: make_line(x, y).ok()?,
        t0: 0.,
        t1: 1.,
        start_vertex_id: fan.x,
        end_vertex_id: fan.y,
        degenerate: false,
        name: None,
    });
    let by_id: BTreeMap<_, _> = trial.edges.iter().map(|e| (e.id, e)).collect();
    let mut inserted = BTreeSet::new();
    for f in &mut trial.shells[0].faces {
        let s = &f.surface;
        for l in &mut f.loops {
            let ring = &mut l.coedges;
            let mut gap = None;
            for c in ring.iter_mut() {
                if c.edge_id == fan.ad || c.edge_id == fan.bc {
                    c.pcurve = refit(s, by_id.get(&c.edge_id)?, c.forward, tol)?;
                }
                if c.id >= next {
                    return None;
                }
            }
            for (i, (a, b)) in ring.iter().zip(ring.iter().cycle().skip(1)).enumerate() {
                let left = ends(by_id.get(&a.edge_id)?, a.forward)[1];
                let right = ends(by_id.get(&b.edge_id)?, b.forward)[0];
                if left == right {
                    continue;
                }
                if gap.is_some()
                    || ![fan.faces[0], fan.faces[2]].contains(&f.id)
                    || !inserted.insert(f.id)
                {
                    return None;
                }
                let forward = left == fan.x;
                if ends(by_id.get(&section)?, forward) != [left, right] {
                    return None;
                }
                let uv = |p| {
                    let q = brep_geometry::project_point_to_surface(s, p).ok()?;
                    Some(Vec3::new(q.u, q.v, 0.))
                };
                let (a, b) = if forward { (x, y) } else { (y, x) };
                let pcurve = make_line(uv(a)?, uv(b)?).ok()?;
                gap = Some((
                    i + 1,
                    CoedgeRecord {
                        id: next,
                        edge_id: section,
                        forward,
                        pcurve,
                    },
                ));
                next = next.checked_add(1)?;
            }
            if let Some((i, c)) = gap {
                ring.insert(i, c);
            }
        }
    }
    if inserted.len() != 2 {
        return None;
    }
    verify(&trial, &[fan.ad, fan.bc, section], tol)?;
    if trial.shells[0].faces.len() != base.shells[0].faces.len() || !trial.validate().is_empty() {
        return None;
    }
    let old = crate::solid_mass_properties(base).ok()?;
    let new = crate::solid_mass_properties(&trial).ok()?;
    // A local split must preserve mass and area to one part in ten million.
    for (a, b) in [
        (old.volume, new.volume),
        (old.surface_area, new.surface_area),
    ] {
        if !(a > 0. && (a - b).abs() <= 1e-7 * a) {
            return None;
        }
    }
    Some(trial)
}
// Only an Euler deficit of two or more can be repaired by replacing a
// collapsed corner with one edge and one vertex instead of two welds.
pub(super) fn attempt(
    builder: &mut super::Assembler,
    shells: &mut Vec<ShellRecord>,
    tol: f64,
    numerator: i64,
    edge_faces: &mut super::HashMap<u64, Vec<usize>>,
) -> Option<i64> {
    if numerator > -2
        || shells.len() != 1
        || shells[0].faces.len() < 4
        || !(tol > 0. && tol.is_finite())
    {
        return None;
    }
    if !crate::imprint::loopback::enabled() {
        return None;
    }
    let r = crate::imprint::loopback::working_resolution()?;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("short section: inspecting deficit={} r={r:e}", -numerator);
    }
    let check = tol.min(r);
    // Common rejection uses a bounded byte per vertex id. Do not build
    // edge and corner maps until there are two open ends and a center.
    let vs = &builder.vertices;
    let es = &builder.edges;
    let mut degree = vec![0u8; vs.len().checked_mul(4)?.checked_add(1)?];
    for e in es {
        for id in ends(e, true) {
            let d = degree.get_mut(usize::try_from(id).ok()?)?;
            *d = d.saturating_add(1);
        }
    }
    if degree.iter().filter(|&&n| n == 1).take(2).count() < 2 || !degree.contains(&2) {
        return None;
    }
    let gaps = gaps(es, shells);
    let mut found = gaps
        .iter()
        .filter_map(|(&mid, g)| candidate(vs, es, mid, g, r, check));
    let fan = found.next()?;
    if found.next().is_some() {
        return None;
    }
    // Reproduce the ordinary weld on copies. Keep every unrelated weld
    // and require this one to have collapsed exactly the three fan ids.
    let mut base = BrepSolid {
        mass_properties_cache: Default::default(),
        cells: Default::default(),
        id: 1,
        vertices: vs.clone(),
        edges: es.clone(),
        shells: shells.clone(),
        genus: 0,
        kind: crate::BodyKind::Solid,
    };
    let (result, _) = super::refusal_bands::repair_deficit(
        &mut base.vertices,
        &mut base.edges,
        &base.shells,
        tol,
        numerator,
    );
    if result != 0 {
        return None;
    }
    // In one shell the vector order is the original face index.
    let index_of = |id| base.shells[0].faces.iter().position(|f| f.id == id);
    let faces = vec![index_of(fan.faces[0])?, index_of(fan.faces[2])?];
    let mut coid = builder.next_coedge_id;
    let mut bridge = None;
    // After an earlier repair the adjacent operand can omit the reverse
    // use of a straight section. With only one unmatched edge, conform
    // cannot merge pairs. Require it to insert precisely the missing use.
    if !base.validate().is_empty() {
        let mut uses = BTreeMap::<Key, usize>::new();
        for c in base
            .shells
            .iter()
            .flat_map(|sh| &sh.faces)
            .flat_map(|f| &f.loops)
            .flat_map(|l| &l.coedges)
        {
            if c.id >= coid {
                return None;
            }
            *uses.entry(c.edge_id).or_default() += 1;
        }
        let mut single = base
            .edges
            .iter()
            .filter(|e| !e.degenerate && uses.get(&e.id) == Some(&1));
        let prior = single.next()?;
        if single.next().is_some()
            || prior.curve.degree != 1
            || prior.curve.control_points.len() != 2
        {
            return None;
        }
        let id = prior.id;
        let count = base.edges.len();
        if super::conform_unmatched_one_use_edges(
            &mut base.vertices,
            &mut base.edges,
            &mut base.shells,
            tol,
        )
        .ok()?
            != 1
            || base.edges.len() != count
            || !base.validate().is_empty()
        {
            return None;
        }
        let idx = base.shells[0].faces.iter().position(|f| {
            f.loops
                .iter()
                .flat_map(|l| &l.coedges)
                .any(|co| co.id == coid && co.edge_id == id)
        })?;
        if edge_faces.get(&id)?.len() != 1 {
            return None;
        }
        verify(&base, &[id], check)?;
        bridge = Some((id, idx));
        coid = coid.checked_add(1)?;
    }
    let id = builder.next_edge_id;
    let next_edge = id.checked_add(1)?;
    let next_coedge = coid.checked_add(2)?;
    let trial = restore(&fan, vs, es, &base, id, coid, check)?;
    if let Some((key, _)) = bridge {
        verify(&trial, &[key], check)?;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "short section: restored edge={id} faces={:?} bridged={}",
            fan.faces,
            bridge.is_some()
        );
    }
    builder.vertices = trial.vertices;
    builder.edges = trial.edges;
    *shells = trial.shells;
    builder.imprint_edges.insert(id);
    builder.next_edge_id = next_edge;
    builder.next_coedge_id = next_coedge;
    if let Some((key, idx)) = bridge {
        edge_faces.entry(key).or_default().push(idx);
    }
    edge_faces.insert(id, faces);
    Some(result)
}

