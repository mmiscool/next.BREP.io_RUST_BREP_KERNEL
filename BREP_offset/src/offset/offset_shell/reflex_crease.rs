//! A convex round on each side of a planar reentrant edge must meet its
//! neighbour in a crease. A vertex blend between the rounds adds material.
//! Detect this configuration on the *mitre* about to be filleted, including
//! a cut piece which still contains an unresolved corner.
use super::{
    BrepSolid, EdgeRecord, FaceRecord, HashMap, KernelRefusal, KernelStage, OffsetShellResultRecord,
};
use crate::recentre;

#[derive(Default)]
struct Corner {
    rounds: usize,
    reflex: bool,
}

pub(super) struct Corners {
    vertices: HashMap<u64, Corner>,
    band: f64,
}

impl Corners {
    pub(super) fn new(scale: f64) -> Self {
        // Same planar predicate and band as the reflex-plane decomposition.
        Self {
            vertices: HashMap::default(),
            band: 1e-9 * scale,
        }
    }

    pub(super) fn round(&mut self, edge: &EdgeRecord) {
        if edge.start_vertex_id != edge.end_vertex_id {
            for id in [edge.start_vertex_id, edge.end_vertex_id] {
                self.vertices.entry(id).or_default().rounds += 1;
            }
        }
    }

    pub(super) fn reflex(
        &mut self,
        edge: &EdgeRecord,
        a: &FaceRecord,
        b: &FaceRecord,
    ) -> Result<(), KernelRefusal> {
        if edge.start_vertex_id != edge.end_vertex_id
            && super::super::rim_welds::planar_surface_frame(&a.surface, self.band)?.is_some()
            && super::super::rim_welds::planar_surface_frame(&b.surface, self.band)?.is_some()
        {
            for id in [edge.start_vertex_id, edge.end_vertex_id] {
                self.vertices.entry(id).or_default().reflex = true;
            }
        }
        Ok(())
    }

    pub(super) fn at_risk(&self) -> Option<u64> {
        self.vertices
            .iter()
            .filter_map(|(&id, c)| (c.reflex && c.rounds >= 2).then_some(id))
            .min()
    }
}

/// A sharp junction can also appear when a concave round shrinks to zero
/// radius. In that case the rolling ball follows the original arc and the
/// end blend is intentional. Check the input too, only after a hit on the
/// mitre. A decomposition leaf without an input cannot claim that exception.
pub(super) fn needs_crease(source: Option<&BrepSolid>) -> Result<bool, KernelRefusal> {
    let Some(source) = source else {
        return Ok(true);
    };
    let mut corners = Corners::new(crate::solid_scale(source).max(1.0));
    super::sharp_join_midpoints(source, true, Some(&mut corners), |_| true)?;
    Ok(corners.at_risk().is_some())
}

/// Retry the recursive decomposition, never the whole-body fillet. Only
/// the original body has a source here. A failed leaf must let its caller
/// try a different cut instead of re-entering decomposition on that leaf.
fn local_growth(source: &BrepSolid, distance: f64) -> Option<BrepSolid> {
    let bounds = recentre::solid_bounds(source);
    let delta = recentre::guard_offset(bounds)?;
    let local = recentre::translate_solid(source, delta).ok()?;
    let _entry = recentre::TranslatedEntry::open(recentre::EntryKind::Guard);
    let planes = super::reflex_planes(&local).ok()?;
    let mut budget = super::REFLEX_BUDGET;
    let built = super::reflex_growth_whole(
        &local,
        &planes,
        distance,
        super::REFLEX_DEPTH,
        &mut budget,
        false,
    )
    .ok()??;
    let world = recentre::translate_solid(&built, delta.scale(-1.0)).ok()?;
    world.validate().is_empty().then_some(world)
}

pub(super) fn recover(
    source: Option<&BrepSolid>,
    distance: f64,
    vertex: u64,
) -> Result<OffsetShellResultRecord, KernelRefusal> {
    if let Some(grown) = source.and_then(|s| local_growth(s, distance)) {
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("offset reflex crease: recovered by local decomposition");
        }
        return Ok(super::piece_growth_record(grown));
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("offset reflex crease: declined unsafe join");
    }
    Err(KernelRefusal::unsupported(
        KernelStage::Refine,
        "offset_reflex_crease",
        format!("offset_solid: could not preserve the crease between the rounds at reflex corner {vertex} of the mitred offset (radius {distance})"),
    ))
}

