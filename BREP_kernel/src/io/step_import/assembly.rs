//! STRUCTURED STEP import: read the product structure and keep it.
//!
//! [`collect_step_solids`] resolves a STEP assembly graph and then throws the
//! structure away — it composes each occurrence's world transform, bakes it
//! into a copy of the part, and returns a flat `Vec<BrepSolid>`. That is the
//! right answer for "import these bodies", and it stays exactly as it is.
//!
//! This module is the other answer. It reads the SAME graph in the SAME single
//! parse and returns it: one [`StepProduct`] per structure node holding that
//! node's own bodies IN ITS OWN LOCAL FRAME, and one [`StepOccurrence`] per
//! structure EDGE — a NEXT_ASSEMBLY_USAGE_OCCURRENCE or a MAPPED_ITEM
//! (`mapped.rs`) — carrying the child→parent placement.
//! **Nothing here is transformed.** Composing the tree — and so choosing what a
//! "component" is — belongs to the caller, which maps products onto parts-library
//! entries and occurrences onto assembly-component instances.
//!
//! Two invariants make that safe:
//!
//! - **ONE parse, each body built ONCE.** The parse is shared with nothing (the
//!   caller passes the text once), and inside it every distinct [`StepBody`] is
//!   reconstructed a single time and cloned into its product, exactly as
//!   `resolve_assembly` caches per body.
//! - **The same walk.** Tree shape, visit order, transform composition and the
//!   cycle guard all come from [`walk_occurrences`], which the flat lane also
//!   uses, so the two lanes cannot drift apart. The kernel test suite asserts
//!   the strong form of this: replaying this module's output through the flat
//!   lane's own `transform_brep` call reproduces `resolve_assembly`'s solids
//!   BIT-for-bit on every assembly fixture, the mixed-unit one included.
//!
//! **Units are resolved PER PRODUCT**, in both lanes, not once per file.
//! `derive_length_scale_mm` picks one global scale out of `HashMap` iteration
//! order, which a mixed-unit assembly — each product representation carrying
//! its own `GLOBAL_UNIT_ASSIGNED_CONTEXT` — makes both wrong and
//! nondeterministic. See [`ProductScales`].

use super::*;
use crate::feature_pipeline::pmi::PmiState;

/// One node of the file's product structure: a PRODUCT_DEFINITION, or a
/// representation that a MAPPED_ITEM instantiates and no product definition owns
/// (`bodies::representation_owner_index`).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StepProduct {
    /// The node's entity id — a PRODUCT_DEFINITION, or the representation that
    /// stands in for one. The stable identity and dedup key either way, because
    /// Part 21 ids are unique within a file.
    pub pd_ref: usize,
    /// `PRODUCT.name`, the representation's name for a node that is one, or
    /// `pd#<id>` when the file carries neither.
    pub name: String,
    /// `PRODUCT.id` — the vendor part number, for the BOM. May be empty.
    ///
    /// The CONSUMER is what makes this durable: the app's assembly intake
    /// records it as `partAttributes.Part_Number` on the part document it mints
    /// (`BREP_render`'s `model_io.rs::part_attributes`), which is the record
    /// `io/step/export_tree.rs` reads back out as `PRODUCT.id`. An intake that
    /// dropped it would silently replace a vendor's part numbers with our own
    /// file names on the first export -> import -> export.
    pub id: String,
    /// This product's OWN solids, in its OWN local frame and at its OWN unit
    /// scale. Empty ⇒ a pure assembly node (structure, no geometry).
    pub bodies: Vec<BrepSolid>,
    /// The styled colour of each entry of `bodies`, PARALLEL to it (index `i`
    /// is body `i`). Default-filled when the file carries no presentation
    /// entities, so it is always the same length as `bodies` and a caller can
    /// `zip` without a length check.
    pub appearances: Vec<BodyAppearance>,
    /// Bodies of this product that did not reconstruct. Graceful degradation:
    /// counted, never fatal, and never a reason to reject the file.
    pub failed_bodies: usize,
    /// The file's PMI that annotates THIS product's own geometry, with
    /// references naming the faces / edges / vertices the part document's
    /// `IMPORT3D1` feature will stamp (`assembly_pmi.rs`).
    ///
    /// ONE lift per PART, however many occurrences place it — an annotation on
    /// a part's face IS an annotation on every instance of that part, which is
    /// the exporter's rule read backwards (`io/step/assembly.rs`: two
    /// instances of one part share the part's `ADVANCED_FACE`s). PMI the file
    /// pinned to a particular INSTANCE is not here; it rides
    /// [`StepAssembly::pmi`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi: Option<PmiState>,
}

/// One occurrence: a placement of `child` inside `parent`, from a NAUO edge or a
/// mapped item.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StepOccurrence {
    /// The entity that IS this occurrence: a NEXT_ASSEMBLY_USAGE_OCCURRENCE, or
    /// the MAPPED_ITEM that placed a shared representation (`mapped.rs`). Part 21
    /// ids are unique per file, so this identifies the occurrence either way, and
    /// consumers order sibling occurrences by it for determinism.
    pub edge_ref: usize,
    /// Index into [`StepAssembly::products`].
    pub parent: usize,
    /// Index into [`StepAssembly::products`].
    pub child: usize,
    /// The instance label ("bolt-3") — see `edge_designator` for which of a
    /// NAUO's several label attributes wins, and what a mapped item contributes.
    pub designator: String,
    /// child-local → parent-local, row-major affine, translations in MILLIMETRES
    /// (scaled by the PARENT representation's unit, which is the frame the
    /// placement is expressed in). NOT a world transform: the caller composes
    /// these down from [`StepAssembly::roots`].
    pub placement: [f64; 16],
    /// RᵀR = I and det R = +1 within 1e-9 — i.e. the placement is a pure
    /// rotation + translation, representable as a translate/rotate component
    /// pose. A mirrored or scaled occurrence has no such representation and its
    /// non-rigid factor must be baked into a distinct part by the caller, which
    /// is what `BREP_render`'s assembly intake does. A MAPPED_ITEM through a
    /// CARTESIAN_TRANSFORMATION_OPERATOR_3D is the placement that makes this
    /// `false` today (`mapped.rs`).
    pub rigid: bool,
    /// This instance's own colour, where the file styles the occurrence apart
    /// from its part (a STEP `CONTEXT_DEPENDENT_OVER_RIDING_STYLED_ITEM` in the
    /// occurrence's context or a style on its MAPPED_ITEM, an IGES 408's
    /// colour). It colours every body the instance places, over the part's own
    /// body colour; `None` leaves the part's colours as they are.
    #[serde(default)]
    pub color: Option<crate::ImportedColor>,
    /// The colour this instance gives each of its child's OWN bodies, parallel
    /// to that product's `bodies`, where the file styles them in this
    /// occurrence's context (`None` for a body it leaves as the part has it).
    /// Empty when it styles none of them.
    #[serde(default)]
    pub body_colors: Vec<Option<crate::ImportedColor>>,
}

/// A STEP file's product structure, with geometry, and without a single
/// transform applied to it.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StepAssembly {
    /// Every product the structure mentions, ordered by ascending `pd_ref`.
    pub products: Vec<StepProduct>,
    /// One entry per structure edge, ordered by ascending `edge_ref`.
    pub occurrences: Vec<StepOccurrence>,
    /// Indices of the products that are never an occurrence child — where a
    /// consumer starts composing world transforms.
    pub roots: Vec<usize>,
    /// The first thing that did not come in: a body that failed to reconstruct,
    /// or a mapping that was refused (`StepMappedItemError`). A refused mapping
    /// is NOT counted in any product's `failed_bodies`, which counts bodies that
    /// failed to BUILD — a placement we cannot express is a different thing, and
    /// the geometry under it built perfectly well.
    pub first_error: Option<String>,
    /// The file's ASSEMBLY-level PMI: annotations the file pinned to an
    /// OCCURRENCE rather than a part, annotations spanning two parts, and
    /// annotations with no geometry of their own (a free note, a saved view).
    ///
    /// References to a component's geometry carry the STEP occurrence chain
    /// they resolve through (`OCCURRENCE_REF_PREFIX`): the kernel cannot know
    /// what the consumer will call its components, so the consumer rewrites
    /// them with `rewrite_occurrence_refs`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi: Option<PmiState>,
    /// What the PMI lift could not do cleanly — a reference naming geometry
    /// this import did not build, an occurrence chain nothing placed. Every
    /// one of these describes a KEPT annotation: PMI is never dropped for want
    /// of a reference, it arrives as a row that reports itself.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_diagnostics: Vec<String>,
    /// Open `SHELL_BASED_SURFACE_MODEL` sheets this lane skipped, summed over
    /// every product's bodies: not solids, so in no product's `failed_bodies`,
    /// and uncounted before 2026-10-12 (`SHEETS_SKIPPED` on the flat lane).
    #[serde(default)]
    pub sheets_skipped: usize,
}

/// What [`read_step_assembly_outline`] reads: the counts an import dialog shows,
/// from the product structure alone, before a single body is built.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct StepAssemblyOutline {
    /// Distinct products the walk reaches that list at least one body.
    pub parts: usize,
    /// Occurrences (root included) of those products: one per placed instance.
    pub instances: usize,
    /// Longest root-to-instance chain of occurrence edges; `1` is a flat
    /// assembly, `> 1` means sub-assemblies exist.
    pub nested_depth: usize,
}

/// Read a STEP file's product structure WITHOUT building any geometry: the
/// parse, the structure edges and the walk of [`read_step_assembly`], stopping
/// before its body builds (the seconds of a real import). It answers whether a
/// file is an assembly, and roughly how big, while the user can still decide
/// what to do with it.
///
/// The counts are what the file DECLARES: a body that later fails to build, or
/// an open sheet the import skips, is still counted here. `Ok(None)` on the
/// same structural grounds `read_step_assembly` gives it (no edges, every edge
/// refused, no reached product lists a body); `Err` for text that is not Part 21.
pub fn read_step_assembly_outline(text: &str) -> Result<Option<StepAssemblyOutline>, String> {
    super::args::boundary(|| read_step_assembly_outline_inner(text))
}

fn read_step_assembly_outline_inner(text: &str) -> Result<Option<StepAssemblyOutline>, String> {
    if !text.contains("ISO-10303-21") {
        return Err("step_import: not an ISO-10303-21 Part 21 file".into());
    }
    let entities = parse_data_section(text)?;
    let global_scale = derive_length_scale_mm(&entities);
    let edges = structure_edges(&entities, &Resolver::new(&entities, global_scale));
    if edges.is_empty() {
        return Ok(None);
    }
    let structure = StructureIndex::new(&entities);
    let mut scales = ProductScales::new(&structure, global_scale);
    let ResolvedEdges { edges, transforms, .. } =
        resolve_structure_edges(&structure, &edges, |node| scales.get(node));
    if edges.is_empty() {
        return Ok(None);
    }
    let mut has_bodies: HashMap<usize, bool> = HashMap::default();
    let resolver = Resolver::new(&entities, global_scale);
    let mut parts: HashSet<usize> = HashSet::default();
    let mut instances = 0usize;
    let mut nested_depth = 0usize;
    walk_occurrences(&resolver, &edges, &transforms, |node| {
        let bodied = *has_bodies.entry(node.pd).or_insert_with(|| {
            let product_resolver = Resolver::new(&entities, scales.get(node.pd));
            !pd_step_bodies(&structure, &product_resolver, node.pd).is_empty()
        });
        if bodied {
            parts.insert(node.pd);
            instances += 1;
            nested_depth = nested_depth.max(node.path.len());
        }
    });
    if instances == 0 {
        return Ok(None);
    }
    Ok(Some(StepAssemblyOutline {
        parts: parts.len(),
        instances,
        nested_depth,
    }))
}

/// Read a STEP file's product structure AND build each product's own bodies, in
/// ONE parse, with each distinct body built ONCE.
///
/// `Ok(None)` when the file carries no assembly structure worth using — no
/// structure edges at all (neither NAUO nor mapped item), or none that the walk
/// reaches a built body through. That is the same condition on which
/// `collect_step_solids` abandons the assembly branch, so a caller can treat
/// `None` as "fall back to the flat lane" and get exactly today's behaviour.
///
/// `Err` only for a file that is not Part 21 or does not parse — a broken
/// *assembly* degrades, it does not fail.
pub fn read_step_assembly(text: &str) -> Result<Option<StepAssembly>, String> {
    super::args::boundary(|| read_step_assembly_inner(text))
}

fn read_step_assembly_inner(text: &str) -> Result<Option<StepAssembly>, String> {
    if !text.contains("ISO-10303-21") {
        return Err("step_import: not an ISO-10303-21 Part 21 file".into());
    }
    let debug_timing = brep_geometry::env_read::var("BREP_DEBUG_STEP_LOOP").is_ok();
    let parse_started = debug_timing.then(web_time::Instant::now);
    let entities = parse_data_section(text)?;
    if let Some(started) = parse_started {
        eprintln!("PHASE parse: {:?} ({} entities)", started.elapsed(), entities.len());
    }
    let mut phase_clock = debug_timing.then(web_time::Instant::now);
    let mut phase = |name: &str| {
        if let Some(started) = phase_clock.as_mut() {
            eprintln!("PHASE assembly {name}: {:?}", started.elapsed());
            *started = web_time::Instant::now();
        }
    };
    let global_scale = derive_length_scale_mm(&entities);
    let edges = structure_edges(&entities, &Resolver::new(&entities, global_scale));
    phase("structure edges");
    if edges.is_empty() {
        return Ok(None); // no product structure: the flat lane is the answer
    }

    let structure = StructureIndex::new(&entities);
    phase("structure index");
    let mut scales = ProductScales::new(&structure, global_scale);

    // Each edge's placement, read at the scale of the representation each of its
    // frames is an item of (§3.6.2): an ITEM_DEFINED_TRANSFORMATION has
    // `transform_item_1` in rep_1 and `transform_item_2` in rep_2, and a mapped
    // item's `mapping_origin` is an item of the CHILD representation, its target
    // of the PARENT's (`mapped.rs`). The rotation blocks are dimensionless and
    // unaffected.
    //
    // A mapping we cannot express as a rigid placement is REFUSED here: its edge
    // is dropped, so nothing under it is instantiated, and the refusal is
    // reported through `first_error`.
    let ResolvedEdges {
        edges,
        transforms,
        refusals,
    } = resolve_structure_edges(&structure, &edges, |node| scales.get(node));
    phase("resolve edges");
    let mut first_error: Option<String> = refusals.first().map(ToString::to_string);
    let mut sheets_skipped = 0usize;
    if edges.is_empty() {
        return Ok(None); // every edge refused: nothing to build a structure from
    }

    // Every structure node the surviving edges mention, by ascending entity id.
    let mut pd_refs: Vec<usize> = edges
        .iter()
        .flat_map(|edge| [edge.parent_pd, edge.child_pd])
        .collect();
    pd_refs.sort_unstable();
    pd_refs.dedup();
    let product_index: HashMap<usize, usize> = pd_refs
        .iter()
        .enumerate()
        .map(|(index, &pd)| (pd, index))
        .collect();

    // Each body built at the unit of the representation that lists it, else
    // its product's (`body_scale`). The cache is keyed by (body, scale) rather
    // than by body alone, as in the flat lane, so a body reached at two units
    // gets a build for each.
    // The file's presentation entities, read ONCE for the whole document.
    let styles = StyleTable::read(&entities);
    // Every per-body resolver derives from this one, so they share its lazily
    // derived angle unit instead of each sweeping the file for it.
    let base = Resolver::new(&entities, global_scale).without_trim_readings();
    let build_part = |(body, scale_key): (StepBody, u64)| {
        // The trim readings are dropped, so the build does not take them.
        let resolver = base.with_length_scale(f64::from_bits(scale_key));
        build_step_body(&resolver, body)
            .map(|(solid, readings)| {
                let appearance = step_body_appearance(&resolver, &styles, body, &solid);
                let source = super::pmi::BodySource::of(&resolver, body, &solid, &readings);
                (solid, appearance, source)
            })
            .map_err(|error| format!("step_import: part body {body:?} failed to build: {error}"))
    };
    // Every distinct (body, scale) the product loop below asks for, in the
    // order it asks, built up front -- in parallel under the `parallel`
    // feature. The loop then only reads the cache.
    let product_scales: Vec<f64> = pd_refs.iter().map(|&pd| scales.get(pd)).collect();
    let mut part_keys: Vec<(StepBody, u64)> = Vec::new();
    {
        let mut seen: HashSet<(StepBody, u64)> = HashSet::default();
        for (&pd, &scale) in pd_refs.iter().zip(&product_scales) {
            let resolver = Resolver::new(&entities, scale);
            let owners = node_representations(&structure, &resolver, pd);
            for body in pd_step_bodies(&structure, &resolver, pd) {
                let key = (body, body_scale(&structure.units, body, &owners, scale).to_bits());
                if seen.insert(key) {
                    part_keys.push(key);
                }
            }
        }
    }
    phase(&format!("body keys ({} distinct bodies)", part_keys.len()));
    // Under the PHASE switch, each body's own build time too, slowest first:
    // which parts an import is waiting on.
    let body_times: std::sync::Mutex<Vec<(std::time::Duration, StepBody, Option<String>)>> = Default::default();
    let timed_build = |key: (StepBody, u64)| {
        let started = debug_timing.then(web_time::Instant::now);
        let built = build_part(key);
        if let Some(started) = started {
            let error = built.as_ref().err().map(|error| error.chars().take(300).collect());
            body_times.lock().expect("timing lock").push((started.elapsed(), key.0, error));
        }
        built
    };
    let mut solid_cache: HashMap<(StepBody, u64), Result<(BrepSolid, BodyAppearance, super::pmi::BodySource), String>> =
        build_distinct_bodies(
            part_keys,
            |(body, _)| step_body_face_count(&base, body),
            &timed_build,
        ).into_iter().collect();
    phase("body builds");
    if debug_timing {
        let mut times = body_times.into_inner().expect("timing lock");
        times.sort_by(|a, b| b.0.cmp(&a.0));
        for (elapsed, body, error) in times.iter().take(15) {
            let outcome = if error.is_some() { " (failed)" } else { "" };
            eprintln!("PHASE assembly   slow body {body:?}: {elapsed:?}{outcome}");
        }
        let failed: Vec<_> = times.iter().filter(|(_, _, error)| error.is_some()).collect();
        let failed_time: std::time::Duration = failed.iter().map(|(elapsed, _, _)| *elapsed).sum();
        eprintln!("PHASE assembly   {} failed bodies took {failed_time:?} in all", failed.len());
        for (elapsed, body, error) in failed {
            eprintln!("PHASE assembly   failed body {body:?} after {elapsed:?}: {}", error.as_deref().unwrap_or(""));
        }
    }
    let mut products: Vec<StepProduct> = Vec::with_capacity(pd_refs.len());
    // The file's own entities of every body that built, in `bodies` order — what
    // an annotation's face or edge is mapped to the part's names through
    // (`assembly_pmi.rs`). Collected only when the file mentions PMI at all,
    // so a plain assembly pays nothing for it.
    let wants_pmi = super::pmi::file_mentions_pmi(text);
    let mut sources: super::assembly_pmi::ProductSources = Vec::with_capacity(pd_refs.len());
    // Each product's built bodies as the entities a style can name them by,
    // parallel to its `bodies`: what an occurrence's own colours are read
    // against.
    let mut body_items: Vec<Vec<Vec<usize>>> = Vec::with_capacity(pd_refs.len());
    for (&pd, &scale) in pd_refs.iter().zip(&product_scales) {
        let resolver = Resolver::new(&entities, scale);
        let mut bodies = Vec::new();
        let mut appearances = Vec::new();
        let mut product_sources = Vec::new();
        let mut failed_bodies = 0usize;
        let mut items = Vec::new();
        let owners = node_representations(&structure, &resolver, pd);
        for body in pd_step_bodies(&structure, &resolver, pd) {
            let scale_key = body_scale(&structure.units, body, &owners, scale).to_bits();
            let built = solid_cache
                .entry((body, scale_key))
                .or_insert_with(|| build_part((body, scale_key)));
            match built {
                // Pushed together, so `bodies` and `appearances` stay parallel
                // through every skip arm below.
                Ok((solid, appearance, source)) => {
                    if wants_pmi {
                        product_sources.push(source.clone());
                    }
                    bodies.push(solid.clone());
                    appearances.push(appearance.clone());
                    items.push(super::bodies::body_style_items(&resolver, body));
                }
                // An OPEN SHELL_BASED_SURFACE_MODEL sheet is not a solid body:
                // skipped, never a failed body, exactly as both other lanes do;
                // counted as a skipped sheet since 2026-10-12.
                Err(_) if matches!(body, StepBody::SurfaceModelShell { .. }) => sheets_skipped += 1,
                Err(error) => {
                    failed_bodies += 1;
                    if first_error.is_none() {
                        first_error = Some(error.clone());
                    }
                }
            }
        }
        sources.push(product_sources);
        body_items.push(items);
        products.push(StepProduct {
            pd_ref: pd,
            name: product_name(&resolver, pd),
            id: product_id(&resolver, pd),
            bodies,
            appearances,
            failed_bodies,
            pmi: None,
        });
    }

    // Which products the structure actually REACHES — through the flat lane's
    // own walk, so the cycle guard and root set are identical. A graph that
    // reaches no geometry is not a structure we can import, so the caller falls
    // back to the flat lane, exactly as `collect_step_solids` does when
    // `resolve_assembly` yields no solid.
    //
    // (One corner differs harmlessly: a body that builds but fails
    // `transform_brep` yields no flat solid, yet counts as reached here.)
    phase("products");
    let mut reached: HashSet<usize> = HashSet::default();
    {
        let resolver = Resolver::new(&entities, global_scale);
        walk_occurrences(&resolver, &edges, &transforms, |node| {
            reached.insert(node.pd);
        });
    }
    let reaches_geometry = products
        .iter()
        .any(|product| !product.bodies.is_empty() && reached.contains(&product.pd_ref));
    if !reaches_geometry {
        return Ok(None);
    }

    let label_resolver = Resolver::new(&entities, global_scale);
    let occurrences: Vec<StepOccurrence> = edges
        .iter()
        .map(|edge| {
            let placement = transforms
                .get(&edge.edge_id)
                .copied()
                .unwrap_or_else(mat4_identity);
            StepOccurrence {
                edge_ref: edge.edge_id,
                parent: product_index[&edge.parent_pd],
                child: product_index[&edge.child_pd],
                designator: edge_designator(&label_resolver, edge),
                placement,
                rigid: transform_is_rigid(&placement),
                color: {
                    let leaf = !edges.iter().any(|other| other.parent_pd == edge.child_pd);
                    let bodies = &body_items[product_index[&edge.child_pd]];
                    styles.occurrence_color(edge.edge_id, leaf.then_some(bodies.as_slice()))
                },
                body_colors: {
                    let colors: Vec<Option<crate::ImportedColor>> = body_items[product_index[&edge.child_pd]]
                        .iter()
                        .map(|items| styles.occurrence_item_color(edge.edge_id, items))
                        .collect();
                    if colors.iter().any(Option::is_some) { colors } else { Vec::new() }
                },
            }
        })
        .collect();

    let roots: Vec<usize> = assembly_roots(&edges)
        .into_iter()
        .map(|pd| product_index[&pd])
        .collect();

    // The file's PMI, split between the part documents this import will mint
    // and the assembly document that places them (`assembly_pmi.rs`). Read
    // here rather than by the consumer because this is where the file text,
    // the parse and each product's own face pairing are all in hand at once —
    // the same reason the geometry is built here.
    phase("walk + occurrences");
    let mut pmi = super::assembly_pmi::AssemblyPmi::default();
    if wants_pmi {
        pmi = super::assembly_pmi::lift(
            text,
            &entities,
            &products,
            &sources,
            &occurrences,
            &roots,
            global_scale,
            |pd| scales.get(pd),
        );
        for (product, state) in products.iter_mut().zip(pmi.per_product.drain(..)) {
            product.pmi = state;
        }
    }

    phase("pmi");
    Ok(Some(StepAssembly {
        products,
        occurrences,
        roots,
        first_error,
        pmi: pmi.assembly,
        pmi_diagnostics: pmi.diagnostics,
        sheets_skipped,
    }))
}

/// Per-product length units, memoised: the fallback for a body or placement
/// frame whose own representation's context names no unit
/// (`RepresentationUnits` answers first, for mapped-item frames too).
///
/// A product's geometry is expressed in the REPRESENTATION_CONTEXT of the shape
/// representation that defines it, and that context carries its own unit
/// assignment. `Resolver` is only `{entities, length_scale}`, so building a
/// product at its own scale costs one struct rebuild — which is the whole
/// implementation of "per-product units".
///
/// Falls back to the file-global scale for a product with no resolvable context
/// (a pure assembly node with no shape representation, typically), so a
/// single-context file resolves to the identical scale everywhere. The flat
/// lane (`resolve_assembly`) reads its scales through this same memo, so the
/// two lanes agree on every file.
pub(super) struct ProductScales<'a> {
    structure: &'a StructureIndex<'a>,
    global: f64,
    cache: HashMap<usize, f64>,
}

impl<'a> ProductScales<'a> {
    pub(super) fn new(structure: &'a StructureIndex<'a>, global: f64) -> Self {
        Self {
            structure,
            global,
            cache: HashMap::default(),
        }
    }

    /// Millimetres per native length unit for `pd`'s own representation. The
    /// candidate SRs come from `pd_root_srs`, which sorts and dedups, so a
    /// product with several representations resolves deterministically (unlike
    /// `derive_length_scale_mm`, which reads whatever the `HashMap` yields).
    pub(super) fn get(&mut self, pd: usize) -> f64 {
        if let Some(&scale) = self.cache.get(&pd) {
            return scale;
        }
        let scale = pd_root_srs(self.structure, pd)
            .into_iter()
            .filter_map(|sr| self.structure.entities.get(&sr).and_then(representation_context))
            .find_map(|context| context_length_scale_mm(self.structure.entities, context))
            .unwrap_or(self.global);
        self.cache.insert(pd, scale);
        scale
    }
}

/// Is this affine's linear block a pure rotation — RᵀR = I and det R = +1 to
/// 1e-9? A mirrored (det = −1) or scaled occurrence is NOT representable as a
/// component pose, and its caller must bake the non-rigid factor into a
/// distinct part rather than silently reuse the unmirrored twin.
///
/// A NAUO placement cannot fail this: it is built from two AXIS2_PLACEMENT_3Ds,
/// and `Resolver::placement` always returns an orthonormal right-handed frame. A
/// MAPPED_ITEM's can, and does — its target may be a
/// CARTESIAN_TRANSFORMATION_OPERATOR_3D with a left-handed triad or a `scale`
/// (`mapped.rs`) — so this flag is now LIVE rather than carried for a future
/// lane, and `mapped-item-mirrored.step` is the fixture that makes it false.
///
/// `false` is not a refusal. It is the statement that this placement is not a
/// component pose, which the caller answers by splitting `world = rigid · factor`
/// and baking `factor` into a distinct part — `BREP_render`'s `split_rigid` /
/// `build_library_entry`, whose mirrored part is named `… (mirrored)` and counted
/// in the import notice's "N mirrored instances baked". The flat import lane bakes
/// the same reflection directly into the posed geometry it returns
/// (`resolve_assembly`, through `transform_brep`'s orientation reversal), so the
/// two lanes agree about what the file means.
pub(super) fn transform_is_rigid(matrix: &Mat4) -> bool {
    crate::AffineTransform { elements: *matrix }.is_rigid(crate::RIGID_TOL)
}

/// The instance label of one structure edge: a mapped item's own name
/// (`mapped::mapped_item_designator`), or a NAUO's designator below.
fn edge_designator(resolver: &Resolver, edge: &AssemblyEdge) -> String {
    match edge.kind {
        StructureEdgeKind::Nauo => nauo_designator(resolver, edge.edge_id),
        StructureEdgeKind::Mapped => mapped_item_designator(resolver, edge.edge_id),
    }
}

/// The instance label of a NAUO —
/// `NEXT_ASSEMBLY_USAGE_OCCURRENCE(id, name, description, relating, related,
/// reference_designator)`.
///
/// Producers disagree about which attribute carries it, so take the first
/// NON-BLANK of `reference_designator` → `name` → `description` → `id`. The
/// three assembly fixtures each land on a different one: AssemblyExample and
/// io1-ac put it in `name`; as1-ug writes `name` as a single space and the real
/// designator ('ROD', 'NUT1', …) in `description`; a producer that fills
/// `reference_designator` is the standard-conforming case and wins outright.
fn nauo_designator(resolver: &Resolver, nauo: usize) -> String {
    let field = |args: &[Value], index: usize| match args.get(index) {
        Some(Value::Str(text)) if !text.trim().is_empty() => Some(text.trim().to_string()),
        _ => None,
    };
    (|| {
        let args = resolver
            .get(nauo)
            .ok()?
            .find("NEXT_ASSEMBLY_USAGE_OCCURRENCE")?;
        field(args, 5)
            .or_else(|| field(args, 1))
            .or_else(|| field(args, 2))
            .or_else(|| field(args, 0))
    })()
    .unwrap_or_else(|| format!("nauo#{nauo}"))
}
