//! A planar face the selection's own blends use up: the radius past which
//! no part of it is left between the blends of its selected edges.
//!
//! Cap selection on the sphere-cylinder union: the bottom
//! cap and the two side arcs filleted together. The rim's convex blend touches
//! the cap along the circle of radius 5 - r about the cylinder's axis, the cap
//! and sphere's concave blend along the circle of radius sqrt((5 + r)^2 - r^2)
//! about the sphere's foot (3.77 off the axis); the cap left between them is
//! empty once the second circle holds the first, from r = 2.0354 (3.77 + 5 - r
//! = sqrt(25 + 10 r)). The kernel builds the selection to r 2.03 and refuses
//! from r 2.05, and its refusal named a missing runout construction, not the
//! radius. This measures that limit from the blends' own contacts, so the
//! refusal can say it.
//!
//! The contacts are exact ball stations ([`super::stations::solve_station`])
//! at samples of each selected edge; a point of the face survives when it is
//! farther (in the face's plane) from every selected edge than that edge's
//! ball touches the face beside it. Only planar faces are judged, and only
//! when every station solves: anything else answers `None`, and the refusal
//! keeps its own text.

use crate::topology::{BrepSolid, FaceRecord};
use crate::{AnalyticSurface, Vec3};

/// `BREP_FILLET_CONSUMED_FACE_LIMIT` (default on): a refusal of a selection
/// whose blends use up a planar face says so, with the largest radius that
/// leaves part of it. Refusal text only; no body changes.
pub fn consumed_face_limit_on() -> bool {
    switch!(live "BREP_FILLET_CONSUMED_FACE_LIMIT", true)
}

/// A face the selection's blends use up at the requested radius.
#[derive(Clone, Debug)]
pub struct ConsumedFace {
    pub face_id: u64,
    pub face_name: Option<String>,
    /// Indices (into the selection) of the selected edges bounding the face.
    pub edges: Vec<usize>,
    /// The largest radius that leaves part of the face, to `LIMIT_TOLERANCE`.
    pub limit: f64,
}

/// Edge samples per selected edge.
const EDGE_SAMPLES: usize = 128;
/// Points per contact-polyline segment for the contact test.
const CONTACT_SUBSAMPLES: usize = 16;
/// Loop samples per boundary edge for the face polygon.
const LOOP_SAMPLES: usize = 48;
/// Grid points per side for the slack search.
const GRID: usize = 48;
/// The limit's bisection stops at this relative width.
const LIMIT_TOLERANCE: f64 = 1e-5;

struct Frame {
    origin: Vec3,
    e1: Vec3,
    e2: Vec3,
}

impl Frame {
    fn flat(&self, p: Vec3) -> [f64; 2] {
        let d = p.sub(self.origin);
        [d.dot(self.e1), d.dot(self.e2)]
    }
}

/// One selected edge bounding the face: its samples in the face's plane and
/// the in-plane distance from each sample to its ball's contact on the face.
struct Band {
    points: Vec<[f64; 2]>,
    widths: Vec<f64>,
    contacts: Vec<[f64; 2]>,
}

fn distance_and_width(band: &Band, p: [f64; 2]) -> (f64, f64) {
    let mut best = (f64::INFINITY, 0.0);
    for i in 0..band.points.len() - 1 {
        let (a, b) = (band.points[i], band.points[i + 1]);
        let ab = [b[0] - a[0], b[1] - a[1]];
        let ap = [p[0] - a[0], p[1] - a[1]];
        let len2 = ab[0] * ab[0] + ab[1] * ab[1];
        let t = if len2 > 0.0 { ((ap[0] * ab[0] + ap[1] * ab[1]) / len2).clamp(0.0, 1.0) } else { 0.0 };
        let d = ((ap[0] - t * ab[0]).powi(2) + (ap[1] - t * ab[1]).powi(2)).sqrt();
        if d < best.0 {
            best = (d, band.widths[i] + t * (band.widths[i + 1] - band.widths[i]));
        }
    }
    best
}

fn inside(polygons: &[Vec<[f64; 2]>], p: [f64; 2]) -> bool {
    let mut odd = false;
    for polygon in polygons {
        let n = polygon.len();
        for i in 0..n {
            let (a, b) = (polygon[i], polygon[(i + 1) % n]);
            if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                odd = !odd;
            }
        }
    }
    odd
}

/// Some point of a band's contact curve lies in the face and outside every
/// other band. Near the limit what is left is a thin sliver between two
/// contact curves (a crescent at the sphere-cylinder cap), which the slack
/// search's grid can step over; the sliver's own boundary is contact curve,
/// so walking the contact curves finds it until it closes.
fn contact_left(polygons: &[Vec<[f64; 2]>], bands: &[Band]) -> bool {
    for (own, band) in bands.iter().enumerate() {
        for i in 0..band.contacts.len() - 1 {
            let (a, b) = (band.contacts[i], band.contacts[i + 1]);
            for k in 0..CONTACT_SUBSAMPLES {
                let f = k as f64 / CONTACT_SUBSAMPLES as f64;
                let p = [a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])];
                if !inside(polygons, p) {
                    continue;
                }
                let clear = bands.iter().enumerate().filter(|(other, _)| *other != own).all(|(_, other)| {
                    let (d, w) = distance_and_width(other, p);
                    d > w
                });
                if clear {
                    return true;
                }
            }
        }
    }
    false
}

/// The largest slack over the face: min over the bands of (distance to the
/// edge - its ball's contact distance); positive when part of the face is left.
fn best_slack(polygons: &[Vec<[f64; 2]>], bands: &[Band]) -> f64 {
    let slack = |p: [f64; 2]| -> f64 {
        if !inside(polygons, p) {
            return f64::NEG_INFINITY;
        }
        bands.iter().map(|band| {
            let (d, w) = distance_and_width(band, p);
            d - w
        }).fold(f64::INFINITY, f64::min)
    };
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in polygons.iter().flatten() {
        lo = [lo[0].min(p[0]), lo[1].min(p[1])];
        hi = [hi[0].max(p[0]), hi[1].max(p[1])];
    }
    let mut seeds: Vec<(f64, [f64; 2])> = Vec::new();
    for i in 0..GRID {
        for j in 0..GRID {
            let p = [
                lo[0] + (hi[0] - lo[0]) * (i as f64 + 0.5) / GRID as f64,
                lo[1] + (hi[1] - lo[1]) * (j as f64 + 0.5) / GRID as f64,
            ];
            seeds.push((slack(p), p));
        }
    }
    seeds.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut best = f64::NEG_INFINITY;
    // Pattern search from the best few grid points.
    for &(mut value, mut p) in seeds.iter().take(6) {
        if !value.is_finite() {
            continue;
        }
        let mut step = (hi[0] - lo[0]).max(hi[1] - lo[1]) / GRID as f64;
        while step > 1e-9 * (1.0 + hi[0].abs().max(hi[1].abs())) {
            let mut moved = false;
            for d in [[step, 0.0], [-step, 0.0], [0.0, step], [0.0, -step], [step, step], [-step, -step], [step, -step], [-step, step]] {
                let q = [p[0] + d[0], p[1] + d[1]];
                let v = slack(q);
                if v > value {
                    (value, p, moved) = (v, q, true);
                }
            }
            if !moved {
                step *= 0.5;
            }
        }
        best = best.max(value);
    }
    best
}

/// The selection's blends at `radius` leave nothing of a planar face they
/// share: that face, and the largest radius that leaves part of it. `None`
/// when no face is used up, or when it cannot be measured.
pub fn consumed_face_limit(solid: &BrepSolid, edge_ids: &[u64], radius: f64) -> Option<ConsumedFace> {
    if !consumed_face_limit_on() || !(radius > 0.0) {
        return None;
    }
    let mates = super::network::stripe_mates(solid, edge_ids, radius).ok()?;
    let scale = solid.vertices.iter().fold(0.0f64, |worst, vertex| worst.max(vertex.point.length())).max(1.0);
    let mut faces: Vec<&FaceRecord> = Vec::new();
    for (_, first, second) in &mates {
        for face in [first.face, second.face] {
            if !faces.iter().any(|known| known.id == face.id) {
                faces.push(face);
            }
        }
    }
    for face in faces {
        let Some(&AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = face.surface.analytic() else { continue };
        let edges: Vec<usize> = mates
            .iter()
            .enumerate()
            .filter(|(_, (_, first, second))| first.face.id == face.id || second.face.id == face.id)
            .map(|(index, _)| index)
            .collect();
        if edges.len() < 2 {
            continue;
        }
        let normal = u_dir.cross(v_dir).normalized().ok()?;
        let e1 = u_dir.normalized().ok()?;
        let frame = Frame { origin, e1, e2: normal.cross(e1) };
        let mut polygons: Vec<Vec<[f64; 2]>> = Vec::new();
        for lp in &face.loops {
            let mut polygon = Vec::new();
            for coedge in &lp.coedges {
                let edge = solid.edges.iter().find(|edge| edge.id == coedge.edge_id)?;
                for k in 0..LOOP_SAMPLES {
                    let f = k as f64 / LOOP_SAMPLES as f64;
                    let f = if coedge.forward { f } else { 1.0 - f };
                    polygon.push(frame.flat(edge.curve.evaluate(edge.t0 + f * (edge.t1 - edge.t0)).ok()?));
                }
            }
            polygons.push(polygon);
        }
        // The face's bands at radius `r`, or None when a station does not solve.
        let bands_at = |r: f64| -> Option<Vec<Band>> {
            let mut bands = Vec::new();
            for &index in &edges {
                let (edge, first, second) = &mates[index];
                let rho = [first.rho * r / radius, second.rho * r / radius];
                let on_first = first.face.id == face.id;
                let mut band = Band { points: Vec::new(), widths: Vec::new(), contacts: Vec::new() };
                for k in 0..=EDGE_SAMPLES {
                    let t = edge.t0 + (edge.t1 - edge.t0) * k as f64 / EDGE_SAMPLES as f64;
                    let (q, tangent) = edge.curve.deriv1(t).ok()?;
                    let a = crate::project_point_to_surface(&first.face.surface, q).ok()?;
                    let b = crate::project_point_to_surface(&second.face.surface, q).ok()?;
                    let uv = super::stations::solve_station(
                        &first.face.surface, &second.face.surface, rho, [a.u, a.v, b.u, b.v], q, tangent, scale,
                    ).ok()?;
                    let contact = if on_first {
                        first.face.surface.evaluate(uv[0], uv[1]).ok()?
                    } else {
                        second.face.surface.evaluate(uv[2], uv[3]).ok()?
                    };
                    let (fq, fc) = (frame.flat(q), frame.flat(contact));
                    band.points.push(fq);
                    band.contacts.push(fc);
                    band.widths.push(((fc[0] - fq[0]).powi(2) + (fc[1] - fq[1]).powi(2)).sqrt());
                }
                bands.push(band);
            }
            Some(bands)
        };
        let left = |r: f64| -> Option<bool> {
            let bands = bands_at(r)?;
            Some(contact_left(&polygons, &bands) || best_slack(&polygons, &bands) > 0.0)
        };
        if left(radius)? {
            continue;
        }
        // A radius that leaves part of the face, then bisect.
        let mut low = radius;
        let mut found = false;
        for _ in 0..12 {
            low *= 0.5;
            if left(low)? {
                found = true;
                break;
            }
        }
        if !found {
            return None;
        }
        let mut high = radius;
        while high - low > LIMIT_TOLERANCE * high {
            let mid = 0.5 * (low + high);
            if left(mid)? {
                low = mid;
            } else {
                high = mid;
            }
        }
        return Some(ConsumedFace { face_id: face.id, face_name: face.name.clone(), edges, limit: low });
    }
    None
}
