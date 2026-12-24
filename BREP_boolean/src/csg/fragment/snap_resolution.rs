//! Bound endpoint snaps in physical space. Source resolution follows the
//! Boolean through each change of units. Carrier and UV extents do not set it.
use super::{face_split::FragmentIndex, BrepSolid, FaceRecord, Vec2, Vec3};

pub(crate) fn enabled() -> bool {
    // Other consumers can establish a resolution without preserving
    // closed sections. Require that protection independently of the frame.
    crate::switch!("BREP_FRAGMENT_SNAP_RESOLUTION", true) && crate::imprint::loopback::enabled()
}

// A closed section's seam is an arbitrary parameter origin. The curve
// intersector may report a tangent there across a real gap. Rule A.1
// forbids that junction if the entire section clears the edge beyond r.
// Positive weights enclose each curve in its Euclidean control box.
pub(crate) fn detached_seam(
    section: &crate::NurbsCurve,
    edge: &crate::NurbsCurve,
    start: Vec3,
    end: Vec3,
) -> bool {
    let Some(r) = crate::imprint::loopback::working_resolution() else {
        return false;
    };
    if !(r > 0.0 && start.sub(end).length() <= r) {
        return false;
    }
    let mut magnitude = 0.0_f64;
    let mut bounds = |curve: &crate::NurbsCurve| {
        let mut box3 = crate::spatial::Aabb::empty();
        for control in &curve.control_points {
            if !(control.w.is_finite() && control.w > 0.0) {
                return None;
            }
            let p = control.point().ok()?;
            if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                return None;
            }
            magnitude = magnitude.max(p.x.abs()).max(p.y.abs()).max(p.z.abs());
            box3.include_point(p);
        }
        (!curve.control_points.is_empty()).then_some(box3)
    };
    let (Some(a), Some(b)) = (bounds(section), bounds(edge)) else {
        return false;
    };
    !a.intersects(b, r + 64.0 * f64::EPSILON * magnitude)
}

#[derive(Clone, Copy)]
pub(super) struct Limit<'a> {
    r: f64,
    others: &'a [BrepSolid],
}

impl<'a> Limit<'a> {
    pub(super) fn read(others: &'a [BrepSolid]) -> Option<Self> {
        if !enabled() || others.is_empty() {
            return None;
        }
        Some(Self {
            r: crate::imprint::loopback::working_resolution()?,
            others,
        })
    }

    // Rule A.1 and C protect a resolvable wall. Rule A.2 is strict at
    // equality and applies at both ends. Rule A.3 forbids joining even
    // isolated vertices that were already distinct on the same input.
    pub(super) fn permits(
        &self,
        solid: &BrepSolid,
        index: &FragmentIndex,
        a: Vec3,
        b: Vec3,
    ) -> bool {
        let d = a.sub(b).length();
        if !(d < self.r) {
            return false;
        }
        if d == 0. {
            return true;
        }
        let clear = |p: Vec3| {
            let da = p.sub(a).length();
            let db = p.sub(b).length();
            da == 0. || db == 0. || (da > 2. * d && db > 2. * d)
        };
        if !index.vertex_points.values().copied().all(clear) {
            return false;
        }
        for input in
            std::iter::once(solid).chain(self.others.iter().filter(|s| !std::ptr::eq(*s, solid)))
        {
            let (mut here, mut there) = (false, false);
            for vertex in &input.vertices {
                let p = vertex.point;
                if !clear(p) {
                    return false;
                }
                here |= p.sub(a).length() == 0.;
                there |= p.sub(b).length() == 0.;
                if here && there {
                    return false;
                }
            }
        }
        true
    }

    pub(super) fn image(
        &self,
        solid: &BrepSolid,
        index: &FragmentIndex,
        face_id: u64,
        a: Vec3,
        b: Vec3,
    ) -> bool {
        let ok = self.permits(solid, index, a, b);
        if !ok && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!(
                "snap stop image f={face_id} d={:e} r={:e}",
                a.sub(b).length(),
                self.r
            );
        }
        ok
    }

    pub(super) fn rim(
        self,
        solid: &BrepSolid,
        index: &FragmentIndex,
        face: &FaceRecord,
        from: Vec2,
        to: Vec2,
        piece: &super::ImprintPieceRecord,
    ) -> bool {
        if from.x == to.x && from.y == to.y {
            return true;
        }
        let (Ok(a), Ok(b)) = (
            face.surface.evaluate(from.x, from.y),
            face.surface.evaluate(to.x, to.y),
        ) else {
            return false;
        };
        // A piece and its pcurve can have opposite orientations. Use the
        // nearer of the two physical anchors. The anchor is not a third
        // vertex merely because lifting its UV moves it by a few ulps.
        let Some(anchor) = [piece.start_vertex_id, piece.end_vertex_id]
            .iter()
            .filter_map(|id| index.vertex_points.get(id).copied())
            .min_by(|p, q| p.sub(a).length().total_cmp(&q.sub(a).length()))
        else {
            return false;
        };
        let ok = a.sub(b).length() < self.r && self.permits(solid, index, anchor, b);
        if !ok && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!(
                "snap stop rim f={} d={:e} r={:e}",
                face.id,
                a.sub(b).length(),
                self.r
            );
        }
        ok
    }

    // Prove that a ring or a closed cut made of straight segments is
    // separated from *every* supporting line, independent of UV scale.
    // A fitted end near its intended junction cannot use this shortcut.
    fn clear_of_rim(
        self,
        solid: &BrepSolid,
        face: &FaceRecord,
        clear: impl Fn(Vec3, Vec3, f64) -> bool,
    ) -> bool {
        if !face.surface.is_affine().unwrap_or(false) {
            return false;
        }
        let mut seen = false;
        for ce in face.loops.iter().flat_map(|l| &l.coedges) {
            let Some(edge) = solid.edges.iter().find(|e| e.id == ce.edge_id) else {
                return false;
            };
            let [p, q] = edge.curve.control_points.as_slice() else {
                return false;
            };
            if edge.degenerate
                || edge.curve.degree != 1
                || !(p.w > 0. && q.w > 0. && p.w.is_finite() && q.w.is_finite())
            {
                return false;
            }
            let (Ok(a), Ok(b)) = (p.point(), q.point()) else {
                return false;
            };
            let Ok(axis) = b.sub(a).normalized() else {
                return false;
            };
            if !clear(a, axis, 64. * f64::EPSILON * a.length().max(b.length())) {
                return false;
            }
            seen = true;
        }
        seen
    }

    // A false tangent used to split the rim at this foot. Without the
    // split there is no nearby boundary vertex to trigger the clearance
    // proof. This only selects candidates for detached(), never a snap.
    pub(super) fn near_unsplit_edge(self, p: Vec3, a: Vec3, b: Vec3, band: f64) -> bool {
        let span = b.sub(a);
        let t = p.sub(a).dot(span) / span.dot(span);
        if !(0. < t && t < 1.) {
            return false;
        }
        let distance = p.sub(a.add(span.scale(t))).length();
        distance > self.r && distance <= band
    }

    // The circle recognizer bounds the entire rational section, including
    // between sample stations. Leave all other ring contacts alone.
    pub(super) fn detached(
        self,
        solid: &BrepSolid,
        face: &FaceRecord,
        circle: Option<(Vec3, Vec3, f64, f64)>,
    ) -> bool {
        let Some((center, _, radius, slack)) = circle else {
            return false;
        };
        self.clear_of_rim(solid, face, |a, axis, pad| {
            let distance = center.sub(a).cross(axis).length();
            distance.is_finite()
                && distance
                    > radius + 4. * slack + self.r + pad + 64. * f64::EPSILON * center.length()
        })
    }

    pub(super) fn closed_cut(
        self,
        solid: &BrepSolid,
        index: &FragmentIndex,
        face: &FaceRecord,
        key: super::FaceKey,
        ids: &[u64],
    ) -> Option<Self> {
        if ids.len() < 3 || !face.surface.is_affine().ok()? {
            return None;
        }
        let mut degree = std::collections::HashMap::new();
        let mut points = Vec::with_capacity(4 * ids.len());
        for id in ids {
            let piece = index.pieces_by_id.get(id)?;
            let pcurve = super::loops::pcurve_for(piece, key).ok()?;
            if piece.shared_edge.is_some()
                || piece.start_vertex_id == piece.end_vertex_id
                || pcurve.degree != 1
                || pcurve.control_points.len() != 2
                || !pcurve
                    .control_points
                    .iter()
                    .all(|p| p.w.is_finite() && p.w > 0.)
            {
                return None;
            }
            for vertex in [piece.start_vertex_id, piece.end_vertex_id] {
                *degree.entry(vertex).or_insert(0usize) += 1;
                points.push(*index.vertex_points.get(&vertex)?);
            }
            for t in pcurve.domain().ok()? {
                let uv = pcurve.evaluate(t).ok()?;
                points.push(face.surface.evaluate(uv.x, uv.y).ok()?);
            }
        }
        if degree.values().any(|&n| n != 2) {
            return None;
        }
        // On an affine face each linear pcurve lies between its lifted
        // endpoints. Require both the lifts and the topology vertices to be
        // strictly on one side of each line, outside the source resolution.
        self.clear_of_rim(solid, face, |a, axis, pad| {
            let Ok(direction) = points[0].sub(a).cross(axis).normalized() else {
                return false;
            };
            points.iter().all(|p| {
                let projected = p.sub(a).cross(axis).dot(direction);
                projected.is_finite() && projected > self.r + pad + 64. * f64::EPSILON * p.length()
            })
        })
        .then_some(self)
    }
}

