//! Keep the prepared classifier for one unchanged face while reading its
//! regions. The ordinary entry hashes the face, including every hole, on
//! each query even when the preparation is in its thread-local cache.
use super::{parameter_point_in_face, FaceRecord, PolygonClass, Vec2};
use crate::classification::{parameter_point_in_face_prepared, prepared_face, PreparedFace};
use crate::env_read::Mode;
use std::rc::Rc;

// In the slotted plate sweep, repeated lookups started to dominate at
// twenty holes. This counts the outer boundary too.
pub(super) const MIN_LOOPS: usize = 21;

pub(super) struct Queries<'a> {
    face: &'a FaceRecord,
    prepared: Option<Rc<PreparedFace>>,
    mode: Mode,
}

impl<'a> Queries<'a> {
    pub(super) fn new(face: &'a FaceRecord, mode: Mode) -> Self {
        Self {
            face,
            prepared: None,
            mode,
        }
    }

    pub(super) fn classify(&mut self, uv: Vec2, tolerance: f64) -> Result<PolygonClass, String> {
        let face = self.face;
        if self.mode == Mode::Off {
            return parameter_point_in_face(face, uv, tolerance);
        }
        let prepared = self.prepared.get_or_insert_with(|| prepared_face(face));
        let class = parameter_point_in_face_prepared(face, prepared, uv, tolerance);
        if self.mode == Mode::Check {
            let expected = parameter_point_in_face(face, uv, tolerance);
            eprintln!(
                "fragment local loops: face={} loops={} same={}",
                face.id,
                face.loops.len(),
                class == expected,
            );
            return expected;
        }
        class
    }
}

