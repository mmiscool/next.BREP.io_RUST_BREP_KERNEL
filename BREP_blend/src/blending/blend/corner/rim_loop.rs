//! The loop of a trimmed cap that carries a re-entrant rim corner.
//!
//! Two convex rounds meeting where a pocket's walls turn leave a run of short
//! edges on the cap, which the horn-torus sector replaces with one arc. Round
//! a boss the cap's only loop holds that run. Round a pocket it is an inner
//! loop: the cap also has its outline, and may have other holes.

use crate::{FaceRecord, Vec3};

fn enabled() -> bool {
    crate::switch!("BREP_FILLET_POCKET_RIM_CORNER", false)
}

/// The index of the loop of `face` with an edge that lies whole within `reach`
/// of `corner`. A cap with several loops is read only with
/// `BREP_FILLET_POCKET_RIM_CORNER` (default off), and only when one loop
/// alone comes there. `ends` gives the end points of a coedge's edge.
pub(super) fn at_corner(face: &FaceRecord, corner: Vec3, reach: f64, ends: impl Fn(&crate::CoedgeRecord) -> Option<(Vec3, Vec3)>) -> Option<usize> {
    if face.loops.len() == 1 {
        return Some(0);
    }
    if !enabled() {
        return None;
    }
    let near = |p: Vec3| p.sub(corner).length() <= reach;
    let mut found = (0..face.loops.len())
        .filter(|&index| face.loops[index].coedges.iter().any(|coedge| ends(coedge).is_some_and(|(a, b)| near(a) && near(b))));
    let first = found.next()?;
    found.next().is_none().then_some(first)
}
