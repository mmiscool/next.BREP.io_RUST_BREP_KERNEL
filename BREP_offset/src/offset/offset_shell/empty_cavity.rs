//! Certify that an inward open shell on a full revolution is the part itself.
//! A retained face sweeps a finite segment of the meridian. Its distance at
//! any azimuth is bounded by the distance to that segment at the same azimuth.
//! An empty intersection of shifted half-planes alone is insufficient near
//! an opening where the nearest point on the line can lie past the rim.

use super::{BrepSolid, OffsetFaceRole, OffsetShellFaceImageRecord, OffsetShellResultRecord, P2};

pub(super) fn unchanged(
    source: &BrepSolid,
    outline: &[P2],
    retained: &[bool],
    reach: f64,
) -> Option<OffsetShellResultRecord> {
    if !reach.is_finite() || reach <= 0.0 {
        return None;
    }
    let mut segments = Vec::new();
    for (i, &start) in outline.iter().enumerate() {
        if retained[i] {
            let run = outline[(i + 1) % outline.len()].sub(start);
            let length2 = run.dot(run);
            if !length2.is_finite() || length2 <= 0.0 {
                return None;
            }
            segments.push((start, run, length2));
        }
    }
    // The convex section is a fan. A triangle is covered if its vertices
    // lie within reach of ONE retained run, since a segment thickened by
    // a disk is convex. Split triangles that straddle two walls. Exhaustion
    // declines to the ordinary cavity search, as does any uncovered point.
    let mut budget = 256;
    for pair in outline[1..].windows(2) {
        if !covered(
            [outline[0], pair[0], pair[1]],
            &segments,
            reach,
            5,
            &mut budget,
        ) {
            return None;
        }
    }
    if !source.validate().is_empty() {
        return None;
    }
    let face_images = source
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .map(|face| OffsetShellFaceImageRecord {
            role: OffsetFaceRole::Source,
            source_face_id: face.id,
        })
        .collect();
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("revolved empty cavity: covered by retained walls");
    }
    Some(OffsetShellResultRecord {
        solid: source.clone(),
        face_images,
    })
}

fn covered(
    triangle: [P2; 3],
    segments: &[(P2, P2, f64)],
    reach: f64,
    depth: usize,
    budget: &mut usize,
) -> bool {
    if *budget == 0 {
        return false;
    }
    *budget -= 1;
    if segments.iter().any(|&(start, run, length2)| {
        triangle.iter().all(|p| {
            let delta = p.sub(start);
            let t = (delta.dot(run) / length2).clamp(0., 1.);
            delta.sub(run.scale(t)).len() < reach
        })
    }) {
        return true;
    }
    if depth == 0 {
        return false;
    }
    let [a, b, c] = triangle;
    let (ab, bc, ca) = (
        a.add(b).scale(0.5),
        b.add(c).scale(0.5),
        c.add(a).scale(0.5),
    );
    [[a, ab, ca], [b, bc, ab], [c, ca, bc], [ab, bc, ca]]
        .into_iter()
        .all(|part| covered(part, segments, reach, depth - 1, budget))
}
