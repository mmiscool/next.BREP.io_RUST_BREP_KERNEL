//! ADAPTIVE RADIUS: a constant-radius fillet that refused is built anyway, with the radius reduced
//! where it must be, and every reduction said.
//!
//! It runs only after the ordinary build, with every rescue it already tries (radius relief
//! included), has refused, and never for a caller error. The selection is split into chains:
//! edges joined at shared vertices, each of which keeps one radius along its length. A chain
//! that builds alone at the requested radius keeps it. The chains that do not are built on top
//! of those at a fixed ladder of smaller radii, the first that gives a sound body standing.
//! Where none does, those chains are left sharp; where that leaves every chain sharp, nothing
//! asked for was built and the fillet refuses, naming the edges. Every body is checked (validate, positive
//! finite volume) before it stands, and the blend notes and approximations a discarded attempt
//! recorded are taken back, so only the shipped walls report.
//!
//! The ladder is fixed, not a bisection: a radius found at the edge of failure is where a build
//! that validates but is wrong is most likely, and a bound by count, not by time, keeps the
//! result the same on a loaded machine.
use crate::{BrepSolid, KernelRefusal, KernelStage, RefusalClass, Vec3};
use brep_topology::solid_mass_properties;

/// The radii tried for a chain that does not build at the requested one, as shares of it.
const LADDER: [f64; 7] = [0.75, 0.5, 0.35, 0.25, 0.15, 0.1, 0.05];

/// More chains than this are not tried one by one: they are reduced together. With at most
/// this many, a build is at most 12 single-chain probes, one build of the chains that fit
/// together (and 12 more one by one where they do not), and 7 rungs per failing chain.
const MAX_CHAINS: usize = 12;

/// Whether a refusal is one the ladder may answer: anything but a caller error read off the
/// selection before any geometry (an edge that does not resolve, a radius that is not a
/// radius: an invalid input at the collect stage), which no smaller radius answers. An input
/// refusal past that stage is the radius against the shape (a ball wider than a face it must
/// lie on), which a smaller one may answer.
pub(crate) fn answers(refusal: &KernelRefusal) -> bool {
    !(matches!(refusal.class, RefusalClass::InvalidInput { .. }) && refusal.stage == KernelStage::Collect)
}

/// One build of `points` (named `names`, parallel to them) on `base` at `radius`, as the caller
/// builds its fillet (its scopes, rescues and names).
pub(crate) type Build<'a> = dyn Fn(&BrepSolid, &[Vec3], Option<&[String]>, f64) -> Result<BrepSolid, KernelRefusal> + 'a;

/// The selection built with its radius reduced where it must be, or `None` where its edges do
/// not resolve on `solid`. Records one blend note per reduction, naming the edges by `labels`
/// (parallel to `points`; their ids without). `notes_mark` is the blend-note ledger's length
/// before the ordinary build that refused (`refused`): what that build recorded is taken back,
/// since its body does not ship. Where no chain builds at any radius, nothing asked for was
/// built: the result is `refused`'s class and stage with a message naming the edges and the
/// smallest radius tried, and no note stands.
///
/// The chains that build alone at the radius keep it: together where they build together,
/// else one after another. Each chain that does not is then built on that body at the
/// ladder's radii, the first that gives a sound body standing, or left sharp.
pub(crate) fn adaptive_round(
    solid: &BrepSolid,
    points: &[Vec3],
    names: Option<&[String]>,
    labels: Option<&[String]>,
    radius: f64,
    notes_mark: usize,
    refused: &KernelRefusal,
    build: &Build<'_>,
) -> Option<Result<BrepSolid, KernelRefusal>> {
    // The chains are built on one another's bodies: a rim picked whole is
    // known as such there too.
    brep_blend::fillet::picked_rim::with_picked(solid, points, || adaptive_round_picked(solid, points, names, labels, radius, notes_mark, refused, build))
}

#[allow(clippy::too_many_arguments)]
fn adaptive_round_picked(
    solid: &BrepSolid,
    points: &[Vec3],
    names: Option<&[String]>,
    labels: Option<&[String]>,
    radius: f64,
    notes_mark: usize,
    refused: &KernelRefusal,
    build: &Build<'_>,
) -> Option<Result<BrepSolid, KernelRefusal>> {
    let ids: Vec<u64> = points.iter().map(|point| brep_blend::fillet::edges::resolve_edge_by_point(solid, *point).ok()).collect::<Option<_>>()?;
    // What the refused build left: its notes, wall reports and repairs, none of which ships.
    brep_blend::blend::blend_notes_truncate(notes_mark);
    drop(brep_blend::blend::take_wall_model_reports());
    drop(crate::take_crossing_repairs());
    let label = |index: usize| {
        labels
            .and_then(|labels| labels.get(index))
            .cloned()
            .unwrap_or_else(|| format!("edge #{}", ids[index]))
    };
    let chains = chains(solid, &ids);
    let pick = |indices: &[usize]| -> (Vec<Vec3>, Option<Vec<String>>) {
        (indices.iter().map(|&i| points[i]).collect(), names.map(|names| indices.iter().filter_map(|&i| names.get(i).cloned()).collect()))
    };
    // What the attempts that stand recorded, held aside: each attempt's operation clears the
    // wall-report ledger as it starts, and a crossing repair reports itself once.
    let kept_reports = std::cell::RefCell::new(Vec::new());
    let kept_repairs = std::cell::RefCell::new(Vec::new());
    // A sound body, or nothing; what an attempt that does not stand recorded is taken back.
    let attempt = |base: &BrepSolid, indices: &[usize], r: f64, keep: bool| -> Option<BrepSolid> {
        let notes = brep_blend::blend::blend_notes_mark();
        let (at, named) = pick(indices);
        let built = build(base, &at, named.as_deref(), r).ok().filter(sound);
        let reports = brep_blend::blend::take_wall_model_reports();
        let repairs = crate::take_crossing_repairs();
        if built.is_some() && keep {
            kept_reports.borrow_mut().extend(reports);
            kept_repairs.borrow_mut().extend(repairs);
        } else {
            brep_blend::blend::blend_notes_truncate(notes);
        }
        built
    };
    let probed = chains.len() > 1 && chains.len() <= MAX_CHAINS;
    // The chains that do not build alone at the requested radius (every chain, unprobed).
    let mut failing: Vec<Vec<usize>> = if probed {
        chains.iter().filter(|chain| attempt(solid, chain, radius, false).is_none()).cloned().collect()
    } else {
        chains.clone()
    };
    let fits: Vec<&Vec<usize>> = chains.iter().filter(|chain| !failing.contains(chain)).collect();
    let mut base: Option<BrepSolid> = None;
    if !fits.is_empty() {
        let together: Vec<usize> = fits.iter().flat_map(|chain| chain.iter().copied()).collect();
        base = attempt(solid, &together, radius, true);
        if base.is_none() {
            for chain in fits {
                match attempt(base.as_ref().unwrap_or(solid), chain, radius, true) {
                    Some(body) => base = Some(body),
                    None => failing.push(chain.clone()),
                }
            }
        }
    }
    let labels_of = |indices: &[usize]| indices.iter().map(|&i| format!("`{}`", label(i))).collect::<Vec<_>>().join(", ");
    // One ladder per failing chain while they are few, else one for them all.
    if !probed {
        failing = vec![failing.concat()];
    }
    for chain in &failing {
        let current = base.as_ref().unwrap_or(solid);
        // No radius makes a rim whole again that the rounds beside it cut.
        if brep_blend::fillet::picked_rim::cut(current, &pick(chain).0) {
            brep_blend::blend::record_blend_note(format!(
                "The {radius} mm round on the neighbouring edges cuts into this closed edge, so it was left sharp. Choose a smaller radius to round both: {}",
                labels_of(chain)
            ));
            continue;
        }
        let mut built = None;
        for share in LADDER {
            let reduced = radius * share;
            if let Some(body) = attempt(current, chain, reduced, true) {
                built = Some((body, reduced));
                break;
            }
        }
        match built {
            Some((body, reduced)) => {
                brep_blend::blend::record_blend_note(format!(
                    "Adaptive radius: r {radius} did not build on {}, built there at r {} instead",
                    labels_of(chain),
                    round_for_note(reduced)
                ));
                base = Some(body);
            }
            None => brep_blend::blend::record_blend_note(format!(
                "Adaptive radius: no radius down to r {} built on {}, left sharp",
                round_for_note(radius * LADDER[LADDER.len() - 1]),
                labels_of(chain)
            )),
        }
    }
    let Some(base) = base else {
        // Every chain is sharp: nothing asked for was built, so the fillet refuses.
        brep_blend::blend::blend_notes_truncate(notes_mark);
        let every: Vec<usize> = (0..ids.len()).collect();
        return Some(Err(KernelRefusal::new(
            refused.class.clone(),
            refused.stage,
            format!(
                "Adaptive radius: no radius down to r {} built on {}, so nothing was rounded ({})",
                round_for_note(radius * LADDER[LADDER.len() - 1]),
                labels_of(&every),
                refused.message
            ),
        )));
    };
    for report in kept_reports.into_inner() {
        brep_blend::blend::record_wall_model_report(report);
    }
    for repair in kept_repairs.into_inner() {
        brep_blend::blend::record_blend_note(repair.to_string());
    }
    Some(Ok(base))
}

/// A body that may stand: it validates and encloses a positive, finite volume.
fn sound(body: &BrepSolid) -> bool {
    body.validate().is_empty() && solid_mass_properties(body).is_ok_and(|mass| mass.volume.is_finite() && mass.volume > 0.0)
}

/// The selection's chains: indices into `ids`, joined where their edges share a vertex.
fn chains(solid: &BrepSolid, ids: &[u64]) -> Vec<Vec<usize>> {
    let ends: Vec<Option<(u64, u64)>> = ids
        .iter()
        .map(|id| solid.edges.iter().find(|edge| edge.id == *id).map(|edge| (edge.start_vertex_id, edge.end_vertex_id)))
        .collect();
    let mut parent: Vec<usize> = (0..ids.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for a in 0..ids.len() {
        for b in a + 1..ids.len() {
            let (Some((a0, a1)), Some((b0, b1))) = (ends[a], ends[b]) else { continue };
            if a0 == b0 || a0 == b1 || a1 == b0 || a1 == b1 {
                let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
                parent[ra] = rb;
            }
        }
    }
    let mut groups: Vec<Vec<usize>> = Vec::new();
    let mut slot: Vec<Option<usize>> = vec![None; ids.len()];
    for i in 0..ids.len() {
        let r = root(&mut parent, i);
        match slot[r] {
            Some(g) => groups[g].push(i),
            None => {
                slot[r] = Some(groups.len());
                groups.push(vec![i]);
            }
        }
    }
    groups
}

/// A radius as a person reads it: four significant decimals, no trailing zeros.
fn round_for_note(r: f64) -> String {
    let text = format!("{r:.4}");
    text.trim_end_matches('0').trim_end_matches('.').to_string()
}

