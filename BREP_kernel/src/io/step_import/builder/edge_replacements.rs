//! Informational measurement of STEP edge replacements on accepted bodies.

use super::*;
use brep_geometry::certified_planar::curve_displacement::sampled_curve_displacement;

const NOTICE_MM: f64 = 0.001;
pub(in crate::step_import) const NOTICE_CODE: &str = "import.replaced_step_edges";

#[derive(Clone, Copy, Debug, Default)]
pub(in crate::step_import) struct EdgeReplacements {
    count: usize,
    largest_mm: f64,
}

impl EdgeReplacements {
    pub(in crate::step_import) fn add(&mut self, other: Self) {
        self.count += other.count;
        self.largest_mm = self.largest_mm.max(other.largest_mm);
    }

    pub(in crate::step_import) fn notice(self) -> Option<String> {
        (self.largest_mm > NOTICE_MM).then(|| {
            let edges = if self.count == 1 { "edge so that it lies on its faces" } else { "edges so that they lie on their faces" };
            format!("STEP import adjusted {} {edges}. Largest sampled move about {} mm.", self.count, two_digits(self.largest_mm))
        })
    }
}

/// `value` to two significant digits.
fn two_digits(value: f64) -> f64 {
    format!("{value:.1e}").parse().unwrap_or(value)
}

impl SolidBuilder<'_> {
    pub(super) fn edge_replacements(&self) -> EdgeReplacements {
        let mut result = EdgeReplacements::default();
        if self.reconciled_edges.is_empty() {
            return result;
        }
        for edge in &self.edges {
            if !self.reconciled_edges.contains(&edge.id) {
                continue;
            }
            result.count += 1;
            let Some(&source) = self.edge_ref_of_edge.get(&edge.id) else {
                continue;
            };
            let whole = self.edge_of_ref.get(&source) == Some(&edge.id);
            match self.replacement_displacement(edge, source, whole) {
                Ok(distance) if distance > NOTICE_MM => {
                    result.largest_mm = result.largest_mm.max(distance)
                }
                _ if debug_flag!(live "BREP_DEBUG_STEP_RECONCILED_TRIMS") => {
                    eprintln!("step.reconciled_trims source=#{source} edge={} displacement_over_{NOTICE_MM}_mm=unconfirmed", edge.id);
                }
                _ => {}
            }
        }
        result
    }

    fn replacement_displacement(
        &self,
        edge: &EdgeRecord,
        source: usize,
        whole: bool,
    ) -> Result<f64, String> {
        let written = self.written_reconciled_edge(source)?;
        let rebuilt = brep_topology::edge_subcurve::edge_subcurve(edge)?;
        let forward = largest_sampled_distance(&rebuilt, &written)?;
        // A seam-split piece covers only part of its written edge. Asking the
        // reverse question on the whole edge would count the other piece as
        // motion. Ordinary edges are checked in both directions.
        if whole {
            Ok(forward.max(largest_sampled_distance(&written, &rebuilt)?))
        } else {
            Ok(forward)
        }
    }

    pub(super) fn written_reconciled_edge(&self, source: usize) -> Result<NurbsCurve, String> {
        let entity = self.resolver.get(source)?;
        let args = entity.find("EDGE_CURVE").ok_or("missing written edge")?;
        let start = arg(args, 1, "EDGE_CURVE")?.as_ref_id()?;
        let end = arg(args, 2, "EDGE_CURVE")?.as_ref_id()?;
        let carrier = arg(args, 3, "EDGE_CURVE")?.as_ref_id()?;
        let same_sense = args.get(4).is_none_or(|value| !value.enum_is("F"));
        self.resolver.resolve_edge_curve(
            carrier,
            self.resolver.step_vertex_point(start)?,
            self.resolver.step_vertex_point(end)?,
            same_sense,
            start == end,
        )
    }
}

fn largest_sampled_distance(from: &NurbsCurve, to: &NurbsCurve) -> Result<f64, String> {
    sampled_curve_displacement(from, to, NOTICE_MM)
        .ok_or_else(|| "STEP edge displacement could not be bounded".into())
}

