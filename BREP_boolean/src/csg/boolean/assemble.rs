pub use super::*;

mod builder;
mod clearance;
mod edge_conform;
pub mod edges;
pub mod finalize;
mod joints;
mod image;
pub mod inherited;
mod carrier_corner;
mod nearest_corner;
mod off_carriers;
pub(super) mod edge_off_carriers;
pub use edge_off_carriers::EdgesOffFaces;

/// How far the edges of `solid` stand off the faces they bound, with the resolution and the own
/// inexactness of the bodies it was made from (`edge_off_carriers`): a reading only, nothing is
/// refused here.
#[doc(hidden)]
pub fn edges_off_faces(solid: &crate::BrepSolid, operands: &[&crate::BrepSolid]) -> Option<EdgesOffFaces> {
    edge_off_carriers::reading(solid, operands)
}
mod pipeline;
mod polish;
mod refusal_bands;
mod refusal_welds;
mod short_section;
mod vertices;
mod weld_ends;

pub use builder::{Assembler, SourceEdge};
pub use edge_conform::edge_interior_lies_on;
pub use finalize::{
    apply_assembly_heal_chain, commit_nearby_edge_endpoints, finalize_assembled_solid,
};
pub use finalize::repair_open_assembly_via_heal_chain;
pub use pipeline::{assemble_fragments, assemble_open_fragments};

thread_local! {
    static EXACT_SECTIONS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Assemble, within `action`, fragments cut along sections a caller computed
/// exactly and classified itself (a dedicated boolean's, such as the swept
/// tori's): the section edges are not rebuilt from
/// their carriers, inherited trims are not refit, and the result's sign is
/// not read from its volume (its faces keep their operands' orientation).
/// Outside it nothing changes.
pub fn with_exact_sections<T>(action: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            EXACT_SECTIONS.with(|flag| flag.set(self.0));
        }
    }
    let _restore = Restore(EXACT_SECTIONS.with(|flag| flag.replace(true)));
    action()
}

pub(crate) fn exact_sections() -> bool {
    EXACT_SECTIONS.with(std::cell::Cell::get)
}
pub use refusal_welds::refresh_derived_genus;
pub use inherited::clear_candidate_memo;
pub(super) use pipeline::assemble_cellular_fragments;
pub(super) use pipeline::{assemble_fragments_inherited_scoped, assemble_fragments_scoped, assemble_fragments_with_sources, AssemblyScope};
pub(super) use edges::{reconstruct_edges_from_carriers, reconstruct_edges_from_carriers_in, restore_edges};
pub use polish::{polish_triple_junction_vertices, polish_triple_junction_vertices_in};
pub(super) use vertices::{restore_vertices, settle_vertices_onto_carriers, settle_vertices_onto_carriers_in};
pub use refusal_welds::conform_unmatched_one_use_edges;

pub use joints::{close_trim_loop_joints, close_trim_loop_joints_in, restore_trims};
