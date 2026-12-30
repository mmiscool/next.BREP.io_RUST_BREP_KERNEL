//! `BREP_LOST_CUT_NOTE` (default on): a Boolean that found no contact between two bodies although points of one lie on both sides of the
//! other has lost a cut. The result stays as it is; the feature says that it may be wrong.
//!
//! A body's boundary that is one piece and passes from inside another body to outside it crosses that one's boundary. So two points of it
//! read on different sides, and an imprint without any contact, cannot both be right. The sides are a sampled reading with margins, no
//! proof (see `body`), so the note says that the result may be wrong; and that nothing is said is no word on the result.
mod body;
pub(crate) mod contact;
mod winding;

use crate::topology::{BrepSolid, CoedgeRecord, FaceRecord, ShellRecord};
use crate::Vec3;
use body::{Body, Why};
use std::collections::HashSet;

/// A Boolean that shipped a body says where it has lost a cut. On by default; `BREP_LOST_CUT_NOTE=0` turns it off.
pub fn enabled() -> bool {
    crate::switch!("BREP_LOST_CUT_NOTE", true)
}

/// Whether anybody would be told; without that nothing is kept.
fn listening() -> bool {
    enabled() && NOTES.with(|notes| notes.borrow().is_some())
}

/// What two operands were asked and found.
#[derive(Clone, Debug, Default)]
pub struct Reading {
    /// Points of one operand asked against the other: found inside, outside, not told.
    pub inside: usize,
    pub outside: usize,
    pub unjudged: usize,
    /// Why a ray or a body gave no answer.
    pub why: Why,
    /// The name of a face with a point inside the other body, of a piece of a boundary that has points outside it too.
    pub found: Option<Option<String>>,
}

thread_local! {
    /// The notes of the feature being built on this thread; none while nobody asks for them.
    static NOTES: std::cell::RefCell<Option<Vec<String>>> = const { std::cell::RefCell::new(None) };
}

/// Whoever wants the notes of what it builds holds one meanwhile; one held within another has its own.
pub struct LostCutNotes {
    outer: Option<Vec<String>>,
}

impl LostCutNotes {
    pub fn listen() -> Self {
        Self { outer: NOTES.with(|notes| notes.replace(Some(Vec::new()))) }
    }

    /// What was noted since.
    pub fn take(self) -> Vec<String> {
        NOTES.with(|notes| notes.borrow_mut().as_mut().map(std::mem::take)).unwrap_or_default()
    }
}

impl Drop for LostCutNotes {
    fn drop(&mut self) {
        let outer = self.outer.take();
        NOTES.with(|notes| *notes.borrow_mut() = outer);
    }
}

/// Notes a cut lost between the `operands` of the Boolean that shipped last on this thread. Asked once, on the operands as they were given.
pub fn note<'a>(operands: impl IntoIterator<Item = &'a BrepSolid>) {
    if !listening() {
        return;
    }
    let seen = contact::take();
    let operands: Vec<&BrepSolid> = operands.into_iter().collect();
    let debug = crate::debug_flag!("BREP_DEBUG_LOST_CUT");
    let [first, second] = operands[..] else { return };
    if seen.empty == 0 || seen.other > 0 {
        if debug {
            eprintln!("lost cut: not asked: {} imprints without contact, {} with it or not read", seen.empty, seen.other);
        }
        return;
    }
    // The body is built and stays, whatever becomes of the asking.
    let reading = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| read([first, second])));
    if debug {
        eprintln!("lost cut: {reading:?}");
    }
    let Ok(Reading { found: Some(name), .. }) = reading else { return };
    let told = text(name.as_deref());
    NOTES.with(|notes| {
        if let Some(notes) = notes.borrow_mut().as_mut() {
            if !notes.contains(&told) {
                notes.push(told);
            }
        }
    });
}

fn text(face: Option<&str>) -> String {
    let place = face.map_or("between two of the bodies put together".to_string(), |name| format!("at face {name}"));
    format!("The app cannot tell inside from outside {place}, so this result may be wrong. Check the body.")
}

/// Asks the points of each operand against the other, until one piece of a boundary is found on both sides.
pub fn read(operands: [&BrepSolid; 2]) -> Reading {
    let mut reading = Reading::default();
    let Some(resolution) = brep_topology::Resolution::of(&operands).map(|resolution| resolution.r) else { return reading };
    // Both have to close: the one whose points are asked, for them to be of one boundary, as much as the one they are asked against.
    let bodies = match operands.map(|solid| Body::of(solid, resolution)) {
        [Ok(first), Ok(second)] => [first, second],
        [Err(reason), _] | [_, Err(reason)] => {
            reading.why.insert(reason, 1);
            return reading;
        }
    };
    // Apart: no point of one can be in the other.
    if !bodies[0].near(bodies[1].held()) {
        return reading;
    }
    for (own, other) in [(0, 1), (1, 0)] {
        for piece in operands[own].shells.iter().flat_map(pieces) {
            if let Some(face) = parted(&piece, &bodies[own], &bodies[other], &mut reading) {
                reading.found = Some(face.name.clone());
                return reading;
            }
        }
    }
    reading
}

/// A face of the piece of a boundary with a point inside `other`, if the piece has a point outside it too. The points: one in each face that
/// is read, the start and the middle of each edge that a trim of the face follows. An edge no trim follows may be anywhere.
///
/// Only what is near the other body can be in it, so that is asked first; and if none of it is inside, the rest is not asked.
fn parted<'a>(piece: &[&'a FaceRecord], own: &Body, other: &Body, reading: &mut Reading) -> Option<&'a FaceRecord> {
    let mut points: Vec<(Vec3, &FaceRecord, &CoedgeRecord)> = Vec::new();
    for face in piece {
        for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
            let edge = own.edge(coedge.edge_id);
            points.extend([edge.t0, 0.5 * (edge.t0 + edge.t1)].into_iter().filter_map(|t| Some((edge.curve.evaluate(t).ok()?, *face, coedge))));
        }
    }
    let (near, far): (Vec<_>, Vec<_>) = points.into_iter().partition(|point| other.near([point.0; 2]));
    let mut inside = None;
    let mut outside = false;
    let mut told = HashSet::new();
    for (at, face, coedge) in near {
        // The two uses of an edge are at one place: the second is asked only where the first was not to be used.
        let key = [at.x, at.y, at.z].map(f64::to_bits);
        if told.contains(&key) {
            continue;
        }
        if !own.follows(face, coedge) {
            *reading.why.entry("an edge its trim does not follow").or_default() += 1;
            continue;
        }
        told.insert(key);
        reading.ask(at, face, other, &mut inside, &mut outside);
        if inside.is_some() && outside {
            return inside;
        }
    }
    for face in piece {
        let Some(at) = own.on_face(face, other, &mut reading.why) else { continue };
        reading.ask(at, face, other, &mut inside, &mut outside);
        if inside.is_some() && outside {
            return inside;
        }
    }
    inside.filter(|_| far.iter().any(|(_, face, coedge)| own.follows(face, coedge)))
}

impl Reading {
    fn ask<'a>(&mut self, at: Vec3, face: &'a FaceRecord, other: &Body, inside: &mut Option<&'a FaceRecord>, outside: &mut bool) {
        match other.side(at, &mut self.why) {
            Some(true) => {
                self.inside += 1;
                inside.get_or_insert(face);
            }
            Some(false) => {
                self.outside += 1;
                *outside = true;
            }
            None => self.unjudged += 1,
        }
    }
}

fn edges(face: &FaceRecord) -> impl Iterator<Item = u64> + '_ {
    face.loops.iter().flat_map(|ring| &ring.coedges).map(|coedge| coedge.edge_id)
}

/// The faces of a shell by its pieces: two that share an edge are of one.
fn pieces(shell: &ShellRecord) -> Vec<Vec<&FaceRecord>> {
    let mut left: Vec<&FaceRecord> = shell.faces.iter().collect();
    let mut pieces = Vec::new();
    while let Some(start) = left.pop() {
        let mut known: HashSet<u64> = edges(start).collect();
        let mut piece = vec![start];
        while let Some(at) = left.iter().position(|face| edges(face).any(|edge| known.contains(&edge))) {
            let face = left.swap_remove(at);
            known.extend(edges(face));
            piece.push(face);
        }
        pieces.push(piece);
    }
    pieces
}

