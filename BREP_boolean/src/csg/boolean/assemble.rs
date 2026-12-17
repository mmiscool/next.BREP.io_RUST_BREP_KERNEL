pub use super::*;

mod builder;
mod clearance;
mod edge_conform;
pub mod edges;
pub mod finalize;
mod joints;
mod image;
pub mod inherited;
mod pipeline;
mod polish;
mod refusal_welds;
mod vertices;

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
/// tori's `BREP_SWEEP_TUBE_BOOLEAN`): the section edges are not rebuilt from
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
    // (off by the switch, the default path reads only that cached flag)
    super::dedicated::dedicated_booleans_on_switch() && EXACT_SECTIONS.with(std::cell::Cell::get)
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
