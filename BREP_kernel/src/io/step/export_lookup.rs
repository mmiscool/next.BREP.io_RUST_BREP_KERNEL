//! Lookup by kernel id while emitting one solid. Entries are never iterated
//! to assign STEP ids. Source traversal still determines the file order.
use super::{BrepSolid, EdgeRecord, HashMap, VertexRecord};

pub(super) struct ExportLookup<'a> {
    vertices: HashMap<u64, &'a VertexRecord>,
    edges: HashMap<u64, &'a EdgeRecord>,
}

impl<'a> ExportLookup<'a> {
    pub(super) fn new(solid: &'a BrepSolid) -> Self {
        // Keep the first occurrence, as the original linear search did.
        let mut vertices =
            HashMap::with_capacity_and_hasher(solid.vertices.len(), Default::default());
        for v in &solid.vertices {
            vertices.entry(v.id).or_insert(v);
        }
        let mut edges = HashMap::with_capacity_and_hasher(solid.edges.len(), Default::default());
        for e in &solid.edges {
            edges.entry(e.id).or_insert(e);
        }
        Self { vertices, edges }
    }

    pub(super) fn vertex(&self, id: u64) -> Result<&'a VertexRecord, String> {
        self.vertices
            .get(&id)
            .copied()
            .ok_or_else(|| format!("export_step: missing vertex {id}"))
    }

    pub(super) fn edge(&self, id: u64) -> Result<&'a EdgeRecord, String> {
        self.edges
            .get(&id)
            .copied()
            .ok_or_else(|| format!("export_step: missing edge {id}"))
    }
}

