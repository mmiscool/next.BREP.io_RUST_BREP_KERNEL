//! Shared memo of raw faces built by the partial-cylinder display band route.

use super::{face_memo, EdgeSamples, FaceRecord, HashMap, Mesh, MeshPurpose};
use crate::env_read::Mode;
use crate::mass_properties::TwoLane;
use std::mem::size_of;
use std::sync::{Mutex, OnceLock};

type Key = [u64; 2];

const BYTE_LIMIT: usize = 16 * 1024 * 1024;
const SLOT_COUNT: usize = 2048;
const DIRECTORY_BYTES: usize =
    SLOT_COUNT * size_of::<Option<Entry>>() + size_of::<OnceLock<Mutex<Cache>>>();
const SWITCH: &str = "BREP_PARTIAL_CYLINDER_FACE_MEMO";

static CACHE: OnceLock<Mutex<Cache>> = OnceLock::new();

struct Entry {
    key: Key,
    mesh: Mesh,
    bytes: usize,
}

struct Cache {
    slots: Box<[Option<Entry>]>,
    bytes: usize,
}

fn buffer_bytes(mesh: &Mesh) -> usize {
    let scalars = mesh.positions.capacity().saturating_add(mesh.normals.capacity());
    let indices = mesh.indices.capacity().saturating_add(mesh.face_ids.capacity());
    scalars.saturating_mul(size_of::<f64>()).saturating_add(indices.saturating_mul(size_of::<u32>()))
}

impl Cache {
    fn new() -> Self {
        let slots = (0..SLOT_COUNT).map(|_| None).collect::<Vec<_>>().into_boxed_slice();
        Self { slots, bytes: DIRECTORY_BYTES }
    }

    fn index(key: Key) -> usize {
        key[0] as usize % SLOT_COUNT
    }

    fn get(&self, key: Key) -> Option<&Mesh> {
        self.slots[Self::index(key)].as_ref().filter(|entry| entry.key == key).map(|entry| &entry.mesh)
    }

    fn insert(&mut self, key: Key, fragment: &Mesh) {
        let reserve_bytes = buffer_bytes(fragment);
        if reserve_bytes > BYTE_LIMIT - DIRECTORY_BYTES || self.get(key).is_some() {
            return;
        }
        let index = Self::index(key);
        if let Some(previous) = self.slots[index].take() {
            self.bytes -= previous.bytes;
        }
        if reserve_bytes > BYTE_LIMIT - self.bytes {
            self.slots.iter_mut().for_each(|slot| *slot = None);
            self.bytes = DIRECTORY_BYTES;
        }
        let mesh = fragment.clone();
        let bytes = buffer_bytes(&mesh);
        if bytes > BYTE_LIMIT - self.bytes {
            return;
        }
        self.slots[index] = Some(Entry { key, mesh, bytes });
        self.bytes += bytes;
    }
}

/// Hash settings once per alternate. Live settings can change between builds,
/// and a check or diagnostic build must run its own comparisons and traces.
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn context(profiling: bool) -> Option<(Key, Mode)> {
    let mode = crate::mode_switch!(live SWITCH, true);
    if mode == Mode::Off || (profiling && mode == Mode::On) {
        return None;
    }
    let has_prefix = |name: &[u8], prefix: &[u8]| {
        name.get(..prefix.len()).is_some_and(|start| start.eq_ignore_ascii_case(prefix))
    };
    #[cfg(not(target_arch = "wasm32"))]
    let mut settings: Vec<_> = std::env::vars_os()
        .filter(|(name, _)| has_prefix(name.as_encoded_bytes(), b"BREP_"))
        .collect();
    settings.sort();
    let mut lane = TwoLane::new();
    for (name, value) in &settings {
        let name = name.as_encoded_bytes();
        // The selector controls how we use a fragment. On and Check use
        // the same key so Check can verify a fragment built in either mode.
        if name.eq_ignore_ascii_case(SWITCH.as_bytes()) {
            if value.as_encoded_bytes() == b"false" {
                return None;
            }
            continue;
        }
        if mode == Mode::On && (value.as_encoded_bytes() == b"check"
            || has_prefix(name, b"BREP_DEBUG_") || has_prefix(name, b"BREP_PROFILE")
            || has_prefix(name, b"BREP_TIME_"))
        {
            return None;
        }
        for bytes in [name, value.as_encoded_bytes()] {
            lane.usize(bytes.len());
            for &byte in bytes {
                lane.u64(u64::from(byte));
            }
        }
    }
    Some((lane.finish(), mode))
}

#[cfg(target_arch = "wasm32")]
pub(super) fn context(_: bool) -> Option<(Key, Mode)> {
    None
}

pub(super) fn key(
    context: Key,
    face: &FaceRecord,
    samples: &HashMap<u64, EdgeSamples>,
    chord: f64,
    purpose: MeshPurpose,
) -> Option<Key> {
    // The ordinary content key hashes the stored surface and pcurve bits
    // and shared samples. This cache is used only for the forced cylinder
    // band route, so it cannot serve a fragment from a different route.
    let mut lane = TwoLane::new();
    lane.bool(crate::env_read::read_once_enabled());
    for word in context.into_iter().chain(face_memo::key(face, samples, chord, purpose)) {
        lane.u64(word);
    }
    Some(lane.finish())
}

fn lookup(key: Key, face_id: u32) -> Option<Mesh> {
    let mut mesh = CACHE.get()?.lock().ok()?.get(key)?.clone();
    mesh.face_ids.fill(face_id);
    Some(mesh)
}

fn store(key: Key, mesh: &Mesh) {
    if let Ok(mut cache) = CACHE.get_or_init(|| Mutex::new(Cache::new())).lock() {
        cache.insert(key, mesh);
    }
}

pub(super) fn read_face(
    key: Key,
    mode: Mode,
    face_id: u32,
    record_id: u64,
    build: impl FnOnce() -> Result<Mesh, String>,
) -> Result<Mesh, String> {
    let cached = lookup(key, face_id);
    if mode == Mode::On {
        if let Some(mesh) = cached {
            return Ok(mesh);
        }
    }
    let fresh = build().map_err(|error| {
        if cached.is_some() {
            eprintln!("{SWITCH} check difference face={record_id} recompute_error={error}");
        }
        error
    })?;
    if let Some(cached) = cached {
        if !same_fragment_bits(&cached, &fresh) {
            eprintln!(
                "{SWITCH} check difference face={record_id} cached_triangles={} fresh_triangles={}",
                cached.indices.len() / 3,
                fresh.indices.len() / 3,
            );
        }
    }
    store(key, &fresh);
    Ok(fresh)
}

pub(super) fn same_fragment_bits(a: &Mesh, b: &Mesh) -> bool {
    let same_values = |a: &[f64], b: &[f64]| {
        a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.to_bits() == b.to_bits())
    };
    a.indices == b.indices && a.face_ids == b.face_ids
        && same_values(&a.positions, &b.positions) && same_values(&a.normals, &b.normals)
}

