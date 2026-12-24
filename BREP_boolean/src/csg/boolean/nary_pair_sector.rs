//! A two-operand n-ary arrangement has just one other solid to
//! classify against. A transverse sector can decide a fragment directly,
//! avoiding rays through the trimmed surfaces of a spline tool.

use super::{
    borders_section, sector_class, BrepSolid, FaceFragmentRecord, ImprintResultRecord, PointClass,
    SectorContext, SectorMode,
};
use crate::env_read::Mode;

pub(in super::super) struct Pair<'a> {
    context: SectorContext<'a>,
    complex: [bool; 2],
    mode: Mode,
}

impl<'a> Pair<'a> {
    pub(in super::super) fn new(
        operands: &'a [BrepSolid],
        imprint: &'a ImprintResultRecord,
        has_cosurface: bool,
        options: &crate::BooleanOptions,
        tolerance: f64,
    ) -> Option<Self> {
        let mode = crate::mode_switch!("BREP_NARY_PAIR_SECTOR", true);
        if mode == Mode::Off || has_cosurface || imprint.pieces.is_empty() {
            return None;
        }
        let [a, b] = operands else { return None };
        if super::super::sector::sector_mode(options) != SectorMode::On {
            return None;
        }
        // Analytic faces already have cheap exact ray intersections.
        let complex = [a, b].map(|body| {
            body.shells
                .iter()
                .flat_map(|s| &s.faces)
                .any(|f| f.surface.analytic().is_none())
        });
        if !complex[0] && !complex[1] {
            return None;
        }
        Some(Self {
            context: SectorContext::new(imprint, a, b, tolerance),
            complex,
            mode,
        })
    }

    fn read(&self, other: usize, fragment: &FaceFragmentRecord) -> Option<PointClass> {
        if !self.complex[other] || !borders_section(fragment) {
            return None;
        }
        // Only use the ordinary binary selector's direct In/Out reading.
        // Tangency ladders, disagreements, shared edges and failed surface
        // evaluations all stay on the existing n-ary path.
        let verdict = sector_class(&self.context, fragment).ok()?;
        let class = verdict.class?;
        if verdict.route != "transverse" || verdict.ladder_steps != 0 || class == PointClass::On {
            return None;
        }
        if self.mode == Mode::On && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!(
                "nary pair sector: operand {} face {} {class:?}",
                fragment.operand, fragment.source_face_id
            );
        }
        Some(class)
    }
}

/// Check mode always returns the original ray result, including any refusal.
pub(super) fn classify(
    pair: Option<&Pair<'_>>,
    other: usize,
    fragment: &FaceFragmentRecord,
    ray: impl FnOnce() -> Result<crate::PointClassification, crate::KernelRefusal>,
) -> Result<crate::PointClassification, crate::KernelRefusal> {
    let Some(pair) = pair else { return ray() };
    let Some(class) = pair.read(other, fragment) else {
        return ray();
    };
    if pair.mode == Mode::On {
        return Ok(crate::PointClassification {
            class,
            on_normal: None,
        });
    }
    let result = ray();
    let old = result.as_ref().ok().map(|v| v.class);
    eprintln!(
        "nary pair check: operand {} face {} sector={class:?} ray={old:?} agree={}",
        fragment.operand,
        fragment.source_face_id,
        old == Some(class)
    );
    result
}
