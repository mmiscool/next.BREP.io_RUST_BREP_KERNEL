use crate::KernelRefusal;
use super::*;
use super::edge_conform::edge_lies_on;

#[path = "weld_span.rs"]
mod weld_span;

/// Last-resort weld for a CLOSED assembly still carrying one-use edges: two
/// geometrically IDENTICAL one-use edges (same span, mutually coincident within
/// tolerance) are one shared boundary that fragmentation duplicated instead of
/// welding — an FP-sensitive miss in `Assembler::edge` (observed only under the
/// wasm build when unioning an extruded partial-revolve SECTOR face back onto
/// its revolve, where a residual off-axis apex leaves near-coincident arc
/// slivers). `conform_overlapping_one_use_edges` only handles PARTIAL overlaps
/// (it splits at a partner's interior vertex); identical spans have no interior
/// split point and slip through. Redirect every coedge of the duplicate onto
/// the survivor with matching orientation so the edge becomes two-use and the
/// shell closes; the now-unused duplicate is dropped by the later
/// used-edge retain. A one-use edge only exists in an ALREADY-BROKEN closed
/// assembly, so this cannot alter a well-formed result, and `validate()` still
/// guards the output.
pub(super) fn weld_identical_coincident_one_use_edges(
    assembler: &mut Assembler,
    faces: &mut [FaceRecord],
) -> Result<bool, KernelRefusal> {
    let mut use_counts = HashMap::<u64, usize>::default();
    for coedge in faces
        .iter()
        .flat_map(|face| &face.loops)
        .flat_map(|loop_record| &loop_record.coedges)
    {
        *use_counts.entry(coedge.edge_id).or_default() += 1;
    }
    let vertex_map = assembler
        .vertices
        .iter()
        .map(|vertex| (vertex.id, vertex.point))
        .collect::<HashMap<_, _>>();
    let one_use = assembler
        .edges
        .iter()
        .filter(|edge| use_counts.get(&edge.id) == Some(&1) && !edge.degenerate)
        .cloned()
        .collect::<Vec<_>>();
    if one_use.len() < 2 {
        return Ok(false);
    }
    let tolerance = assembler.tolerance.max(1e-3);
    // duplicate edge id -> (survivor id, flip coedge orientation)
    let mut redirect = HashMap::<u64, (u64, bool)>::default();
    // Sharing an edge also identifies its two endpoint pairs. Leaving the
    // duplicate's neighbours on separate vertices opens their loops even when
    // every edge has two coedges. Plan the endpoint identifications atomically,
    // rejecting any plan that would collapse an existing non-degenerate edge.
    let mut vertex_redirect = HashMap::<u64, u64>::default();
    fn root(redirect: &HashMap<u64, u64>, mut id: u64) -> u64 {
        while let Some(&next) = redirect.get(&id) {
            id = next;
        }
        id
    }
    for (index, survivor) in one_use.iter().enumerate() {
        if redirect.contains_key(&survivor.id) {
            continue;
        }
        let survivor_start = vertex_map[&survivor.start_vertex_id];
        let survivor_end = vertex_map[&survivor.end_vertex_id];
        for duplicate in one_use.iter().skip(index + 1) {
            if redirect.contains_key(&duplicate.id) {
                continue;
            }
            let duplicate_start = vertex_map[&duplicate.start_vertex_id];
            let duplicate_end = vertex_map[&duplicate.end_vertex_id];
            let aligned_error = survivor_start.sub(duplicate_start).length()
                .max(survivor_end.sub(duplicate_end).length());
            let reversed_error = survivor_start.sub(duplicate_end).length()
                .max(survivor_end.sub(duplicate_start).length());
            let aligned = aligned_error <= tolerance;
            let reversed = reversed_error <= tolerance;
            if !aligned && !reversed {
                continue;
            }
            // Endpoint coincidence alone can pair a chord with a bulged arc:
            // require the whole spans to lie on each other before welding.
            let coincident_span = (edge_lies_on(survivor, duplicate, tolerance)?
                && edge_lies_on(duplicate, survivor, tolerance)?)
                // Endpoint coincidence is already established by `aligned`/
                // `reversed`. When a duplicate's CURVE endpoint drifts a whisker
                // off its own vertex (an imported SSI endpoint a couple 1e-4
                // short — the very corner that also broke the face-111 cut), its
                // 0.0/1.0 samples project just OUTSIDE the survivor's [0,1] span,
                // so the full-span `edge_lies_on` spuriously fails one direction
                // on a fraction-range technicality while the spans genuinely
                // coincide. Fall back to an INTERIOR-only span check (0.25/0.5/
                // 0.75) for a pair whose endpoints already match. Additive: only
                // rescues welds the strict test rejects, and a chord-vs-bulged-
                // arc still fails because the interior sagitta exceeds tolerance.
                || (edge_interior_lies_on(survivor, duplicate, tolerance)?
                    && edge_interior_lies_on(duplicate, survivor, tolerance)?);
            if !coincident_span {
                continue;
            }
            // A short edge can fit BOTH endpoint correspondences inside the
            // repair band. The band admits the weld; the closer correspondence
            // determines its direction. Otherwise an aligned micro-edge is
            // reversed merely because its length is smaller than the band.
            let flip = reversed && (!aligned || reversed_error <= aligned_error);
            let mut proposed = vertex_redirect.clone();
            let pairs = if flip {
                [(duplicate.start_vertex_id, survivor.end_vertex_id),
                 (duplicate.end_vertex_id, survivor.start_vertex_id)]
            } else {
                [(duplicate.start_vertex_id, survivor.start_vertex_id),
                 (duplicate.end_vertex_id, survivor.end_vertex_id)]
            };
            for (from, to) in pairs {
                let (from, to) = (root(&proposed, from), root(&proposed, to));
                if from != to {
                    proposed.insert(from, to);
                }
            }
            if proposed.keys().any(|id|
                vertex_map[id].sub(vertex_map[&root(&proposed, *id)]).length() > tolerance
            ) || assembler.edges.iter().any(|edge| {
                !edge.degenerate && edge.start_vertex_id != edge.end_vertex_id
                    && root(&proposed, edge.start_vertex_id)
                        == root(&proposed, edge.end_vertex_id)
            }) {
                continue;
            }
            vertex_redirect = proposed;
            redirect.insert(duplicate.id, (survivor.id, flip));
        }
    }
    if redirect.is_empty() {
        return Ok(false);
    }
    for edge in &mut assembler.edges {
        let start = root(&vertex_redirect, edge.start_vertex_id);
        let end = root(&vertex_redirect, edge.end_vertex_id);
        if start == edge.start_vertex_id && end == edge.end_vertex_id {
            continue;
        }
        let curve = super::builder::snap_edge_curve_endpoints(
            edge.curve.clone(), edge.t0, edge.t1,
            vertex_map[&start], vertex_map[&end],
        )?;
        let [t0, t1] = curve.domain().map_err(|error|
            crate::KernelRefusal::internal(crate::KernelStage::Sew,
                "assemble.refusal_welds", error.to_string()))?;
        edge.curve = curve;
        edge.t0 = t0;
        edge.t1 = t1;
        edge.start_vertex_id = start;
        edge.end_vertex_id = end;
    }
    for face in faces.iter_mut() {
        for loop_record in &mut face.loops {
            for coedge in &mut loop_record.coedges {
                if let Some(&(survivor_id, flip)) = redirect.get(&coedge.edge_id) {
                    coedge.edge_id = survivor_id;
                    if flip {
                        coedge.forward = !coedge.forward;
                    }
                }
            }
        }
    }
    Ok(true)
}

/// Weld near-duplicate vertices left by tangency-degraded SSI endpoints (see
/// call site).  Greedy nearest-first over pairs closer than a √tol-scaled band,
/// skipping pairs already joined by a non-degenerate edge (welding those would
/// collapse the edge).  The survivor is the vertex its incident curve endpoints
/// agree with best (the operand's exact vertex, not the marched seam end); the
/// loser's edges are re-pointed and any curve endpoint that no longer lands on
/// the surviving vertex is clamped onto it (only when the edge parameter is the
/// curve's own domain end, so trimmed sub-curves are never distorted).  Returns
/// zero or one so the caller can recheck the genus after every weld.
pub(super) fn weld_tangency_duplicate_vertices(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    tolerance: f64,
    local: bool,
    allow_retry: &mut bool,
    rejected: &mut bool,
) -> usize {
    let band = tangency_weld_band(vertices, tolerance, local);
    // Only the deficit gate calls here. Searching the bounded retry shell
    // in the same sorted list lets every nearer admissible pair go first.
    // The caller checks the genus again after each successful weld.
    let legacy = if local { legacy_tangency_band(vertices, tolerance) } else { band };
    let search = if local && *allow_retry {
        legacy.min(10.0 * band).max(band)
    } else {
        band
    };

    let mut connected = rustc_hash::FxHashSet::<(u64, u64)>::default();
    for edge in edges.iter().filter(|edge| !edge.degenerate) {
        let (a, b) = (edge.start_vertex_id, edge.end_vertex_id);
        connected.insert((a.min(b), a.max(b)));
    }

    let mut pairs: Vec<(f64, u64, u64)> = Vec::new();
    for (i, a) in vertices.iter().enumerate() {
        for b in vertices.iter().skip(i + 1) {
            let distance = a.point.sub(b.point).length();
            if distance < search.max(legacy) && !connected.contains(&(a.id.min(b.id), a.id.max(b.id))) {
                if distance < search {
                    pairs.push((distance, a.id, b.id));
                } else {
                    // The bounded search excluded a pair available to the
                    // old pass. Only then can replay restore a missed weld.
                    *rejected = true;
                }
            }
        }
    }
    pairs.sort_by(|x, y| x.0.partial_cmp(&y.0).expect("finite distances"));

    let endpoint_error = vertex_endpoint_error;

    // Only one pair per Euler check. Never consume a farther pair just
    // because an incident short edge vetoed the nearest duplicate. That
    // would spend the deficit while leaving its actual corners open.
    if let Some((distance, a, b)) = pairs.first().copied() {
        let mut local_snap = local;
        let band = if local {
            let retry = distance >= band;
            let cap = refusal_bands::capped_band(edges, a, b, if retry { search } else { band });
            if retry {
                *allow_retry = false;
            }
            if distance >= cap {
                // A nearest pair recovered here is already a legacy weld.
                let legacy = legacy.min(10.0 * band);
                if distance >= legacy {
                    return 0;
                }
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("tangency nearest legacy: {a}/{b} distance={distance:e} cap={cap:e}");
                }
                local_snap = false;
                legacy
            } else {
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("local tangency weld: retry={retry} band={cap:e}");
                }
                cap
            }
        } else {
            band
        };
        let (survivor, loser) =
            if endpoint_error(vertices, edges, a) <= endpoint_error(vertices, edges, b) {
                (a, b)
            } else {
                (b, a)
            };
        weld_vertex_onto_with_policy(vertices, edges, loser, survivor, band, local_snap);
        return 1;
    }
    0
}

/// Weld band of the tangency repairs: tangent-order marching drift is
/// O(√tol·scale); 10× headroom, floored at the model tolerance itself.
fn tangency_weld_band(vertices: &[VertexRecord], tolerance: f64, local: bool) -> f64 {
    if local {
        let scale = refusal_bands::extent(vertices);
        let band = (tolerance.max(1e-12).sqrt() * scale * 10.0).max(tolerance * 10.0);
        if brep_geometry::env_read::var("BREP_DEBUG_BOOL").is_ok() {
            eprintln!("boolean assembly tangency band {band:.6e}");
        }
        return band;
    }
    legacy_tangency_band(vertices, tolerance)
}

fn legacy_tangency_band(vertices: &[VertexRecord], tolerance: f64) -> f64 {
    let scale = vertices
        .iter()
        .map(|v| v.point.length())
        .fold(1.0_f64, f64::max);
    (tolerance.max(1e-12).sqrt() * scale * 10.0).max(tolerance * 10.0)
}

/// How well a vertex's incident curve endpoints agree with its position —
/// the exact operand vertex scores ~0, a drifted section endpoint ~O(band).
fn vertex_endpoint_error(vertices: &[VertexRecord], edges: &[EdgeRecord], id: u64) -> f64 {
    let point = match vertices.iter().find(|v| v.id == id) {
        Some(v) => v.point,
        None => return f64::INFINITY,
    };
    let mut worst = 0.0_f64;
    for edge in edges.iter().filter(|edge| !edge.degenerate) {
        if edge.start_vertex_id == id {
            if let Ok(p) = edge.curve.evaluate(edge.t0) {
                worst = worst.max(p.sub(point).length());
            }
        }
        if edge.end_vertex_id == id {
            if let Ok(p) = edge.curve.evaluate(edge.t1) {
                worst = worst.max(p.sub(point).length());
            }
        }
    }
    worst
}

/// CLOSED CORNERS: the open-corner weld also shuts a corner that is NOT section-to-section when both its
/// edges are already used twice (closed everywhere else, so no conformance
/// lane, which reads one-use edges only, has anything to do there) and its
/// two vertices lie within ten identity tolerances
/// ([`CLOSED_CORNER_IDENTITIES`]). nist-ctc-02's tub less its cavity (reflex
/// stops placed exactly, 2026-12-02): at the corner where the tub's prism
/// plane meets its reflex fillet tangentially, the tub's own edges end
/// 3.3e-5 mm apart (1.3e-7 in the arrangement's frame, past the 1e-7 vertex
/// weld), so the arrangement made two vertices of the operand's one, both of
/// its faces' loops open there, and the subtract refused as invalid topology.
/// The tangency band is not used for such a corner: an operand's own short
/// edges (8e-6 there) must stay, and the live-edge check keeps any pair an
/// edge joins apart.
///
/// The reach, in identity tolerances, of the closed-corner weld.
const CLOSED_CORNER_IDENTITIES: f64 = 10.0;

/// OPEN-CORNER WELD (repair-not-refuse): a loop whose consecutive SECTION
/// coedges end on two DIFFERENT vertices within the tangency band is welded
/// shut there.
///
/// Where two section curves cross at an isolated tangent node — the two
/// ellipses of an equal-radius cylinder pair meet at the points where the
/// cylinders are tangent — each curve is split at the node by its own face's
/// arrangement, and the two split points disagree by the arrangement's chord
/// error (measured 1.4e-5 on the 2026-10-11 report's r = 5 pair, against the
/// assembler's 1e-7 vertex weld). A loop that walks from one curve onto the
/// other at the node then has an open corner: the result a SUBTRACT leaves
/// there (the cut body pinched into two pieces touching at the node) carries
/// eight of them and refused as `invalid topology`, while the union's and
/// the intersection's single-shell results happened to be caught by the
/// Euler-gated duplicate-vertex weld below — a gate that reads `2S − χ` and
/// is blind to a pinch BETWEEN two shells, whose shared vertex keeps the
/// count integral.
///
/// The node's signature is a corner where BOTH coedges are section edges
/// (`section_edges`: the imprint's pieces and the sub-edges the arrangement
/// derived from them, every edge without an operand boundary key): two
/// curves the imprint minted, meeting at two vertices a chord error apart.
/// A corner between a section edge and an
/// operand edge, or between two operand edges, is a different defect — a
/// section clipped short of a rim, a hairline sliver bridging a gap — with
/// its own lanes (`conform_unmatched_one_use_edges`, the heal chain), and
/// welding it pre-empts them: measured on the ABC `00000312#p7 × sphere`
/// fixture, where an unrestricted corner weld chained three vertices into
/// one and closed a sliver edge onto itself. Hence the restriction, and the
/// connectivity test against the LIVE edges before every weld: a pair an
/// edge joins is never welded, however the pass reached it. The survivor is
/// the vertex its incident curves agree with better (the exact node), and
/// the drifted curve endpoints are clamped onto it. Returns the surviving
/// vertex ids (the debug line names them).
pub(super) fn weld_open_loop_corners(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    faces: &[FaceRecord],
    section_edges: &HashSet<u64>,
    tolerance: f64,
) -> Vec<u64> {
    let band = tangency_weld_band(vertices, tolerance, refusal_bands::local());
    let debug = brep_geometry::env_read::var("BREP_DEBUG_BOOL").is_ok();
    let closed_reach = CLOSED_CORNER_IDENTITIES * tolerance.max(1e-7);
    let mut survivors = Vec::new();
    // Welds chain (a corner's loser may be another corner's survivor), so
    // the scan repeats until a pass welds nothing.
    loop {
        let endpoints: HashMap<u64, (u64, u64)> = edges
            .iter()
            .map(|edge| (edge.id, (edge.start_vertex_id, edge.end_vertex_id)))
            .collect();
        let point = |id: u64| vertices.iter().find(|v| v.id == id).map(|v| v.point);
        let mut pairs: Vec<(f64, u64, u64, bool)> = Vec::new();
        // Uses of every edge, for the closed corners below.
        let mut uses: HashMap<u64, usize> = HashMap::default();
        for coedge in faces.iter().flat_map(|face| &face.loops).flat_map(|lp| &lp.coedges) {
            *uses.entry(coedge.edge_id).or_default() += 1;
        }
        for loop_record in faces.iter().flat_map(|face| &face.loops) {
            let count = loop_record.coedges.len();
            for index in 0..count {
                let current = &loop_record.coedges[index];
                let next = &loop_record.coedges[(index + 1) % count];
                let (current_section, next_section) =
                    (section_edges.contains(&current.edge_id), section_edges.contains(&next.edge_id));
                let closed = !(current_section && next_section)
                    && uses.get(&current.edge_id) == Some(&2)
                    && uses.get(&next.edge_id) == Some(&2);
                if !(current_section && next_section) && !closed {
                    continue;
                }
                let (Some(&(s0, e0)), Some(&(s1, e1))) =
                    (endpoints.get(&current.edge_id), endpoints.get(&next.edge_id))
                else {
                    continue;
                };
                let leaving = if current.forward { e0 } else { s0 };
                let arriving = if next.forward { s1 } else { e1 };
                if leaving == arriving {
                    continue;
                }
                let key = (leaving.min(arriving), leaving.max(arriving));
                if pairs.iter().any(|(_, a, b, _)| (*a, *b) == key) {
                    continue;
                }
                let (Some(a), Some(b)) = (point(leaving), point(arriving)) else {
                    continue;
                };
                let distance = a.sub(b).length();
                if distance <= if closed { closed_reach } else { band } {
                    pairs.push((distance, key.0, key.1, closed));
                }
            }
        }
        if pairs.is_empty() {
            break;
        }
        pairs.sort_by(|x, y| x.0.partial_cmp(&y.0).expect("finite distances"));
        let mut welded = 0usize;
        for (distance, a, b, closed) in pairs {
            if !vertices.iter().any(|v| v.id == a) || !vertices.iter().any(|v| v.id == b) {
                continue; // consumed by an earlier weld of this pass
            }
            // Against the LIVE edges: an earlier weld of this pass may have
            // re-pointed an edge onto one of the pair.
            let joined = edges.iter().any(|edge| {
                !edge.degenerate
                    && ((edge.start_vertex_id == a && edge.end_vertex_id == b)
                        || (edge.start_vertex_id == b && edge.end_vertex_id == a))
            });
            if joined {
                continue;
            }
            let band = if refusal_bands::local() {
                let cap = refusal_bands::capped_band(edges, a, b, band);
                if distance > cap {
                    continue;
                }
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!("local corner weld: band={cap:e}");
                }
                cap
            } else {
                band
            };
            if debug {
                eprintln!(
                    "boolean assembly: open section corner between vertices {a} and {b}, {distance:.3e} apart (band {band:.3e})"
                );
            }
            let (survivor, loser) = if vertex_endpoint_error(vertices, edges, a)
                <= vertex_endpoint_error(vertices, edges, b)
            {
                (a, b)
            } else {
                (b, a)
            };
            if closed && brep_geometry::env_read::var("BREP_DEBUG_CLOSED_CORNER").is_ok() {
                eprintln!("closed-corner weld: vertices {loser} onto {survivor}, {distance:.3e} apart");
            }
            weld_vertex_onto(vertices, edges, loser, survivor, band);
            survivors.push(survivor);
            welded += 1;
        }
        if welded == 0 {
            break;
        }
    }
    survivors.sort_unstable();
    survivors.dedup();
    survivors
}

/// Give every vertex used by edges of MORE THAN ONE shell its own vertex
/// record per shell, so two edge-disconnected shells touching at a point are
/// two closed manifold shells rather than one complex pinched at a vertex.
/// Shells are edge-connected face groups, so a vertex used by two of them is
/// exactly a point contact between separate bodies: the subtract that cuts a
/// cylinder with an equal-radius crossing cylinder leaves two pieces that
/// touch at the two tangent points, and nothing else. One node there may be
/// welded by the assembler's own vertex weld (the two ellipses' split points
/// within 1e-7) and the other by the open-corner weld above, so this reads
/// the shells, not the welds: a shared vertex of EITHER origin would leave
/// `V − E + F` one short per contact — an odd count refuses outright, an
/// even one validates with a genus read as 1. Returns the records added.
pub(super) fn split_vertices_shared_across_shells(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    shells: &[ShellRecord],
    next_vertex_id: &mut u64,
) -> usize {
    if shells.len() < 2 {
        return 0;
    }
    let mut shell_of_edge: HashMap<u64, usize> = HashMap::default();
    for (shell_index, shell) in shells.iter().enumerate() {
        for coedge in shell
            .faces
            .iter()
            .flat_map(|face| &face.loops)
            .flat_map(|loop_record| &loop_record.coedges)
        {
            shell_of_edge.insert(coedge.edge_id, shell_index);
        }
    }
    // vertex id → the shells whose edges use it, in shell order.
    let mut shells_of_vertex: HashMap<u64, Vec<usize>> = HashMap::default();
    for edge in edges.iter() {
        let Some(&shell_index) = shell_of_edge.get(&edge.id) else {
            continue;
        };
        for vertex_id in [edge.start_vertex_id, edge.end_vertex_id] {
            let users = shells_of_vertex.entry(vertex_id).or_default();
            if !users.contains(&shell_index) {
                users.push(shell_index);
            }
        }
    }
    let mut shared: Vec<(u64, Vec<usize>)> = shells_of_vertex
        .into_iter()
        .filter(|(_, users)| users.len() > 1)
        .collect();
    shared.sort_unstable();
    let mut added = 0usize;
    for (vertex_id, mut users) in shared {
        let Some(point) = vertices.iter().find(|v| v.id == vertex_id).map(|v| v.point) else {
            continue;
        };
        users.sort_unstable();
        // The first shell keeps the record; every other shell gets a copy.
        for &shell_index in users.iter().skip(1) {
            let copy = *next_vertex_id;
            *next_vertex_id += 1;
            vertices.push(VertexRecord { id: copy, point });
            for edge in edges.iter_mut() {
                if shell_of_edge.get(&edge.id) != Some(&shell_index) {
                    continue;
                }
                if edge.start_vertex_id == vertex_id {
                    edge.start_vertex_id = copy;
                }
                if edge.end_vertex_id == vertex_id {
                    edge.end_vertex_id = copy;
                }
            }
            added += 1;
        }
    }
    added
}

/// A vertex where ONE shell touches itself (the ball bored by Viviani's
/// cylinder: two slivers meeting at the tangent node) carries two or more
/// separate fans of faces: walking corner to corner around it never gets from
/// one to the other. Counted once, it knocks the Euler characteristic off by
/// one per extra fan and the genus reads non-integral. Each fan past the first
/// gets its own copy of the vertex, as two shells touching at a point get one
/// each ([`split_vertices_shared_across_shells`]), so the count reads the
/// surface the solid has. A fan is a class of edge ends at the vertex, joined
/// by each face corner there (the end of one coedge and the start of the next)
/// and by a degenerate edge's two ends. Returns the copies added.
pub(super) fn split_pinched_vertices_by_fan(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    shells: &[ShellRecord],
    next_vertex_id: &mut u64,
) -> usize {
    let index_of: HashMap<u64, usize> = edges.iter().enumerate().map(|(index, edge)| (edge.id, index)).collect();
    // An edge end: (edge index, true for its start).
    type End = (usize, bool);
    let vertex_of = |edges: &[EdgeRecord], end: End| if end.1 { edges[end.0].start_vertex_id } else { edges[end.0].end_vertex_id };
    let mut parent: HashMap<End, End> = HashMap::default();
    fn find(parent: &mut HashMap<End, End>, end: End) -> End {
        let mut root = end;
        while let Some(&next) = parent.get(&root) {
            if next == root {
                break;
            }
            root = next;
        }
        parent.insert(end, root);
        root
    }
    let union = |parent: &mut HashMap<End, End>, a: End, b: End| {
        let (ra, rb) = (find(parent, a), find(parent, b));
        if ra != rb {
            parent.insert(ra.max(rb), ra.min(rb));
        }
    };
    for (index, edge) in edges.iter().enumerate() {
        parent.entry((index, true)).or_insert((index, true));
        parent.entry((index, false)).or_insert((index, false));
        if edge.degenerate {
            union(&mut parent, (index, true), (index, false));
        }
    }
    for loop_record in shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| &face.loops) {
        let count = loop_record.coedges.len();
        for at in 0..count {
            let (here, next) = (&loop_record.coedges[at], &loop_record.coedges[(at + 1) % count]);
            let (Some(&a), Some(&b)) = (index_of.get(&here.edge_id), index_of.get(&next.edge_id)) else {
                continue;
            };
            // The coedge's end, then the next coedge's start.
            let end_of_here: End = (a, !here.forward);
            let start_of_next: End = (b, next.forward);
            if vertex_of(edges, end_of_here) == vertex_of(edges, start_of_next) {
                union(&mut parent, end_of_here, start_of_next);
            }
        }
    }
    // vertex → its fans (root → the ends in it), in a stable order.
    let mut fans: std::collections::BTreeMap<u64, std::collections::BTreeMap<End, Vec<End>>> = Default::default();
    for index in 0..edges.len() {
        for start in [true, false] {
            let end = (index, start);
            let root = find(&mut parent, end);
            fans.entry(vertex_of(edges, end)).or_default().entry(root).or_default().push(end);
        }
    }
    let mut added = 0usize;
    for (vertex_id, groups) in fans {
        if groups.len() < 2 {
            continue;
        }
        let Some(point) = vertices.iter().find(|vertex| vertex.id == vertex_id).map(|vertex| vertex.point) else {
            continue;
        };
        for (_, ends) in groups.into_iter().skip(1) {
            let copy = *next_vertex_id;
            *next_vertex_id += 1;
            vertices.push(VertexRecord { id: copy, point });
            for (index, start) in ends {
                if start {
                    edges[index].start_vertex_id = copy;
                } else {
                    edges[index].end_vertex_id = copy;
                }
            }
            added += 1;
        }
    }
    added
}

/// Re-point every edge endpoint from `loser` to `survivor`, clamp curve
/// domain-end endpoints that drifted (by less than `band`) onto the surviving
/// vertex, and drop the losing vertex record.  Shared by the tangency
/// duplicate-vertex weld and the edge-conformance merge lane.
pub(super) fn weld_vertex_onto(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    loser: u64,
    survivor: u64,
    band: f64,
) {
    weld_vertex_onto_with_policy(vertices, edges, loser, survivor, band, refusal_bands::local());
}

fn weld_vertex_onto_with_policy(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut [EdgeRecord],
    loser: u64,
    survivor: u64,
    band: f64,
    local: bool,
) {
    let Some(target) = vertices.iter().find(|v| v.id == survivor).map(|v| v.point) else {
        return;
    };
    if let Some(given_up) = vertices.iter().find(|v| v.id == loser) {
        super::weld_ends::pair(survivor, given_up.point);
    }
    for edge in edges.iter_mut() {
        super::weld_ends::note(edge, loser, survivor);
        if edge.start_vertex_id == loser {
            edge.start_vertex_id = survivor;
        }
        if edge.end_vertex_id == loser {
            edge.end_vertex_id = survivor;
        }
        if edge.degenerate {
            continue;
        }
        // Clamp drifted curve endpoints onto the surviving vertex.
        if edge.start_vertex_id == survivor || edge.end_vertex_id == survivor {
            if let Ok([d0, d1]) = edge.curve.domain() {
                if crate::switch!("BREP_WELD_TRIM_USED_SPAN", true) {
                    if let Some(curve) = weld_span::snapped(edge, [d0, d1], survivor, target, band) {
                        edge.curve = curve;
                        continue;
                    }
                }
                if edge.start_vertex_id == survivor && refusal_bands::at_boundary(edge.t0, d0, d0, d1, local) {
                    if let Ok(p) = edge.curve.evaluate(edge.t0) {
                        let gap = p.sub(target).length();
                        if gap > 0.0 && gap < band {
                            let w = edge.curve.control_points[0].w;
                            edge.curve.control_points_mut()[0] = crate::Vec4 {
                                x: target.x * w,
                                y: target.y * w,
                                z: target.z * w,
                                w,
                            };
                        }
                    }
                }
                if edge.end_vertex_id == survivor && refusal_bands::at_boundary(edge.t1, d1, d0, d1, local) {
                    if let Ok(p) = edge.curve.evaluate(edge.t1) {
                        let gap = p.sub(target).length();
                        if gap > 0.0 && gap < band {
                            let last = edge.curve.control_points.len() - 1;
                            let w = edge.curve.control_points[last].w;
                            edge.curve.control_points_mut()[last] = crate::Vec4 {
                                x: target.x * w,
                                y: target.y * w,
                                z: target.z * w,
                                w,
                            };
                        }
                    }
                }
            }
        }
    }
    super::weld_ends::done(edges, survivor);
    vertices.retain(|v| v.id != loser);
}

/// EDGE-conformance repair for an otherwise-refused CLOSED assembly — the
/// edge-level sibling of `weld_tangency_duplicate_vertices`.  Tangency-degraded
/// SSI endpoints converge only O(√tol·scale) from the operand's exact station
/// (measured 1.568e-4 on the scale-14 extruded-boss fixture at tol 1e-7, where
/// √tol·scale ≈ 4.4e-3), so nearby face boundaries can follow the same locus
/// within that band yet be emitted as DIFFERENT edges/trims that the assembler
/// weld (exact-band) cannot unify.  Two deterministic lanes, each verified
/// geometrically before any mutation:
///
/// 1. MERGE — two one-use edges from different loops whose spans mutually lie
///    within the band and whose endpoints correspond pairwise are one boundary
///    emitted twice.  The lower (degree, id) record survives (operand
///    analytics beat marched SSI fits); the loser's coedge is redirected onto
///    it with a pcurve rebuilt on its own face's surface, and the loser's
///    endpoint vertices are welded onto the survivor's.
/// 2. BRIDGE — a loop that is OPEN between vertices va→vb whose gap is exactly
///    spanned by a one-use edge of ANOTHER loop (the hairline sliver the
///    neighbour's arrangement split created but this face's did not) gets a
///    conforming coedge of that edge inserted with the opposite sense and a
///    pcurve built on the gap face's surface.
///
/// Runs ONLY from refusal paths, so it can never alter a succeeding boolean;
/// the caller re-runs the Euler check and the final full `validate()` still
/// gates the result.  Returns the number of repairs applied.
pub fn conform_unmatched_one_use_edges(
    vertices: &mut Vec<VertexRecord>,
    edges: &mut Vec<EdgeRecord>,
    shells: &mut [ShellRecord],
    tolerance: f64,
) -> Result<usize, KernelRefusal> {
    let scale = if refusal_bands::local() {
        refusal_bands::extent(vertices)
    } else {
        vertices.iter().map(|v| v.point.length()).fold(1.0_f64, f64::max)
    };
    // SSI tangency drift is O(√tol·scale); no headroom multiplier (the band is
    // already ~28× the measured drift), floored at 10× the model tolerance and
    // therefore far below any feature size the arrangement can represent.
    let band = (tolerance.max(1e-12).sqrt() * scale).max(tolerance * 10.0);
    let fit_tolerance = tolerance.max(band / 10.0);
    let pcurve_limit = KernelTolerances::for_scale(scale, tolerance).pcurve_consistency;
    let debug = brep_geometry::env_read::var("BREP_DEBUG_BOOL").is_ok();

    // edge id -> every (shell, face, loop, coedge, forward) use.
    fn collect_uses(
        shells: &[ShellRecord],
    ) -> HashMap<u64, Vec<(usize, usize, usize, usize, bool)>> {
        let mut uses = HashMap::<u64, Vec<(usize, usize, usize, usize, bool)>>::default();
        for (shell_index, shell) in shells.iter().enumerate() {
            for (face_index, face) in shell.faces.iter().enumerate() {
                for (loop_index, loop_record) in face.loops.iter().enumerate() {
                    for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
                        uses.entry(coedge.edge_id).or_default().push((
                            shell_index,
                            face_index,
                            loop_index,
                            coedge_index,
                            coedge.forward,
                        ));
                    }
                }
            }
        }
        uses
    }

    let mut repairs = 0usize;

    // LANE A: merge duplicated hairline one-use pairs.
    {
        let uses = collect_uses(shells);
        let vertex_point = vertices
            .iter()
            .map(|v| (v.id, v.point))
            .collect::<HashMap<_, _>>();
        let mut one_use = edges
            .iter()
            .filter(|edge| !edge.degenerate && uses.get(&edge.id).map(Vec::len) == Some(1))
            .map(|edge| edge.id)
            .collect::<Vec<_>>();
        one_use.sort_unstable();
        let mut consumed = HashSet::<u64>::default();
        // (survivor id, loser id, reversed correspondence)
        let mut merges = Vec::<(u64, u64, bool)>::new();
        for (index, &first_id) in one_use.iter().enumerate() {
            if consumed.contains(&first_id) {
                continue;
            }
            for &second_id in &one_use[index + 1..] {
                if consumed.contains(&second_id) {
                    continue;
                }
                let first = edges.iter().find(|edge| edge.id == first_id).unwrap();
                let second = edges.iter().find(|edge| edge.id == second_id).unwrap();
                // Never merge two edges of the same face loop.
                let first_use = uses[&first_id][0];
                let second_use = uses[&second_id][0];
                if (first_use.0, first_use.1, first_use.2)
                    == (second_use.0, second_use.1, second_use.2)
                {
                    continue;
                }
                let (Some(&fs), Some(&fe), Some(&ss), Some(&se)) = (
                    vertex_point.get(&first.start_vertex_id),
                    vertex_point.get(&first.end_vertex_id),
                    vertex_point.get(&second.start_vertex_id),
                    vertex_point.get(&second.end_vertex_id),
                ) else {
                    continue;
                };
                let aligned = fs.sub(ss).length() <= band && fe.sub(se).length() <= band;
                let reversed = fs.sub(se).length() <= band && fe.sub(ss).length() <= band;
                if !aligned && !reversed {
                    continue;
                }
                if !(edge_lies_on(first, second, band)? && edge_lies_on(second, first, band)?) {
                    continue;
                }
                let first_wins = (first.curve.degree, first.id) <= (second.curve.degree, second.id);
                let (survivor, loser) = if first_wins {
                    (first_id, second_id)
                } else {
                    (second_id, first_id)
                };
                merges.push((survivor, loser, !aligned));
                consumed.insert(first_id);
                consumed.insert(second_id);
                break;
            }
        }
        for (survivor_id, loser_id, reversed) in merges {
            let survivor = edges
                .iter()
                .find(|edge| edge.id == survivor_id)
                .unwrap()
                .clone();
            let loser = edges
                .iter()
                .find(|edge| edge.id == loser_id)
                .unwrap()
                .clone();
            if !(survivor.t0.is_finite() && survivor.t1.is_finite() && survivor.t0 < survivor.t1) {
                continue;
            }
            // Evaluate both endpoint welds against the current edge table,
            // including changes from earlier successful merges. Close rims
            // cannot authorize erasing an existing material-thickness edge.
            let survivor_pair = if reversed {
                [survivor.end_vertex_id, survivor.start_vertex_id]
            } else {
                [survivor.start_vertex_id, survivor.end_vertex_id]
            };
            let endpoint_pairs = [loser.start_vertex_id, loser.end_vertex_id]
                .into_iter().zip(survivor_pair).collect::<Vec<_>>();
            // Check both endpoint pairs before rewriting any coedge.
            let mut caps = [band; 2];
            if refusal_bands::local() {
                for (i, &(a, b)) in endpoint_pairs.iter().enumerate() {
                    if a != b {
                        caps[i] = refusal_bands::capped_band(edges, a, b, band);
                    }
                }
                if endpoint_pairs.iter().zip(caps).any(|(&(a, b), cap)| {
                    a != b && match (vertex_point.get(&a), vertex_point.get(&b)) {
                        (Some(from), Some(to)) => from.sub(*to).length() > cap,
                        _ => true,
                    }
                }) {
                    continue;
                }
            }
            let redirected = |mut id| {
                for &(from, to) in &endpoint_pairs {
                    if id == from { id = to; }
                }
                id
            };
            if edges.iter().any(|edge| !edge.degenerate
                && edge.start_vertex_id != edge.end_vertex_id
                && redirected(edge.start_vertex_id) == redirected(edge.end_vertex_id)) {
                if debug {
                    eprintln!("conform: merge {loser_id}->{survivor_id} rejected (collapses an existing edge)");
                }
                continue;
            }
            let (shell_index, face_index, loop_index, coedge_index, old_forward) =
                uses[&loser_id][0];
            let new_forward = if reversed { !old_forward } else { old_forward };
            let face = &mut shells[shell_index].faces[face_index];
            let Ok(pcurve) = build_pcurve_on_surface_range(
                &face.surface,
                &survivor.curve,
                survivor.t0,
                survivor.t1,
                new_forward,
                fit_tolerance,
            ) else {
                continue;
            };
            let Ok(error) = adaptive_coedge_error(
                &face.surface,
                &pcurve,
                &survivor.curve,
                &survivor,
                new_forward,
                pcurve_limit,
            ) else {
                continue;
            };
            if error > pcurve_limit {
                if debug {
                    eprintln!(
                        "conform: merge {loser_id}->{survivor_id} rejected (pcurve error {error:.2e} > {pcurve_limit:.2e})"
                    );
                }
                continue;
            }
            {
                let coedge = &mut face.loops[loop_index].coedges[coedge_index];
                coedge.edge_id = survivor_id;
                coedge.forward = new_forward;
                coedge.pcurve = pcurve;
            }
            edges.retain(|edge| edge.id != loser_id);
            if refusal_bands::local() && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                eprintln!("local conformance weld: band={band:e}");
            }
            for ((loser_vertex, survivor_vertex), band) in endpoint_pairs.into_iter().zip(caps) {
                if loser_vertex != survivor_vertex {
                    weld_vertex_onto(vertices, edges, loser_vertex, survivor_vertex, band);
                }
            }
            if debug {
                eprintln!(
                    "conform: merged duplicate one-use edge {loser_id} onto {survivor_id} (reversed={reversed})"
                );
            }
            repairs += 1;
        }
    }

    // LANE B: bridge open loop gaps with an existing one-use edge.
    {
        let uses = collect_uses(shells);
        let edge_by_id = edges
            .iter()
            .map(|edge| (edge.id, edge.clone()))
            .collect::<HashMap<_, _>>();
        let mut sorted_edge_ids = edges
            .iter()
            .filter(|edge| !edge.degenerate)
            .map(|edge| edge.id)
            .collect::<Vec<_>>();
        sorted_edge_ids.sort_unstable();
        let mut next_coedge_id = shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .flat_map(|face| &face.loops)
            .flat_map(|loop_record| &loop_record.coedges)
            .map(|coedge| coedge.id)
            .max()
            .unwrap_or(0)
            + 1;
        let mut consumed = HashSet::<u64>::default();
        // (shell, face, loop, insert position, coedge)
        let mut plans = Vec::<(usize, usize, usize, usize, CoedgeRecord)>::new();
        for (shell_index, shell) in shells.iter().enumerate() {
            for (face_index, face) in shell.faces.iter().enumerate() {
                for (loop_index, loop_record) in face.loops.iter().enumerate() {
                    let count = loop_record.coedges.len();
                    if count == 0 {
                        continue;
                    }
                    for position in 0..count {
                        let current = &loop_record.coedges[position];
                        let next = &loop_record.coedges[(position + 1) % count];
                        let (Some(current_edge), Some(next_edge)) = (
                            edge_by_id.get(&current.edge_id),
                            edge_by_id.get(&next.edge_id),
                        ) else {
                            continue;
                        };
                        let gap_start = if current.forward {
                            current_edge.end_vertex_id
                        } else {
                            current_edge.start_vertex_id
                        };
                        let gap_end = if next.forward {
                            next_edge.start_vertex_id
                        } else {
                            next_edge.end_vertex_id
                        };
                        if gap_start == gap_end {
                            continue;
                        }
                        for &candidate_id in &sorted_edge_ids {
                            if consumed.contains(&candidate_id) {
                                continue;
                            }
                            let Some(edge_uses) = uses.get(&candidate_id) else {
                                continue;
                            };
                            if edge_uses.len() != 1 {
                                continue;
                            }
                            let (use_shell, use_face, use_loop, _, use_forward) = edge_uses[0];
                            if (use_shell, use_face, use_loop)
                                == (shell_index, face_index, loop_index)
                            {
                                continue;
                            }
                            let edge = &edge_by_id[&candidate_id];
                            let forward = if edge.start_vertex_id == gap_start
                                && edge.end_vertex_id == gap_end
                            {
                                true
                            } else if edge.end_vertex_id == gap_start
                                && edge.start_vertex_id == gap_end
                            {
                                false
                            } else {
                                continue;
                            };
                            // A manifold edge is traversed once in each sense.
                            if use_forward == forward {
                                continue;
                            }
                            if !(edge.t0.is_finite() && edge.t1.is_finite() && edge.t0 < edge.t1) {
                                continue;
                            }
                            let Ok(pcurve) = build_pcurve_on_surface_range(
                                &face.surface,
                                &edge.curve,
                                edge.t0,
                                edge.t1,
                                forward,
                                fit_tolerance,
                            ) else {
                                continue;
                            };
                            let Ok(error) = adaptive_coedge_error(
                                &face.surface,
                                &pcurve,
                                &edge.curve,
                                edge,
                                forward,
                                pcurve_limit,
                            ) else {
                                continue;
                            };
                            if error > pcurve_limit {
                                if debug {
                                    eprintln!(
                                        "conform: bridge of edge {candidate_id} into face {} rejected (pcurve error {error:.2e} > {pcurve_limit:.2e})",
                                        face.id
                                    );
                                }
                                continue;
                            }
                            plans.push((
                                shell_index,
                                face_index,
                                loop_index,
                                position + 1,
                                CoedgeRecord {
                                    id: next_coedge_id,
                                    edge_id: candidate_id,
                                    forward,
                                    pcurve,
                                },
                            ));
                            next_coedge_id += 1;
                            consumed.insert(candidate_id);
                            if debug {
                                eprintln!(
                                    "conform: bridging open gap in face {} loop {} with one-use edge {candidate_id} (forward={forward})",
                                    face.id, loop_index
                                );
                            }
                            break;
                        }
                    }
                }
            }
        }
        // Apply per loop in descending position so earlier insertions do not
        // shift later ones.
        plans.sort_by(|a, b| (a.0, a.1, a.2, b.3).cmp(&(b.0, b.1, b.2, a.3)));
        for (shell_index, face_index, loop_index, position, coedge) in plans {
            shells[shell_index].faces[face_index].loops[loop_index]
                .coedges
                .insert(position, coedge);
            repairs += 1;
        }
    }

    Ok(repairs)
}

/// Recompute the derived genus with the same shell-aware Euler formula
/// `validate()` checks against (left untouched when the counts do not give an
/// integral genus — validation then reports the real defect).
pub fn refresh_derived_genus(solid: &mut BrepSolid) {
    let hole_count = solid.bounding_hole_count();
    let face_count: i64 = solid
        .shells
        .iter()
        .map(|shell| shell.faces.len() as i64)
        .sum();
    let edge_count = solid.edges.iter().filter(|edge| !edge.degenerate).count() as i64;
    let live_vertices = solid
        .edges
        .iter()
        .filter(|edge| !edge.degenerate)
        .flat_map(|edge| [edge.start_vertex_id, edge.end_vertex_id])
        .collect::<HashSet<_>>();
    let vertex_count = solid
        .vertices
        .iter()
        .filter(|vertex| live_vertices.contains(&vertex.id))
        .count() as i64;
    let euler = vertex_count - edge_count + face_count - hole_count;
    let numerator = solid.shells.len() as i64 * 2 - euler;
    if numerator >= 0 && numerator % 2 == 0 {
        solid.genus = numerator / 2;
    }
}

