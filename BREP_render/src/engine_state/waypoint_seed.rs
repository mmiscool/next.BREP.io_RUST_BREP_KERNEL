//! Where a NEW routing waypoint (`WP`) starts: on the route it is meant to
//! steer, or in the harness or the view, instead of at the origin whatever the
//! view (where the owner found it). With no harness and the view centred on
//! the origin, the view's centre IS the origin, and that is where it starts.
//!
//! - A selected ROUTE (a spline `SP`: its edge `{id}:SplineEdge`, its sheet, an
//!   anchor of it, or its harness bundle `WireHarness:{id}…`): the route's
//!   arc-length midpoint, its direction along the route there.
//! - Two selected NEIGHBOURING anchors of one spline (`{id}:P{i}`, `{id}:P{i+1}`):
//!   the middle of the curve between them, along it.
//! - Otherwise: the middle of the harness (every spline's drawn curve and every
//!   bundle) when the document has one, else where the view's centre line
//!   meets the XY plane.
//!
//! The curve is the DRAWN polyline of the spline's edges, which on a held
//! segment is already the solved wire (`history_ops`), so the seed lies on what
//! the user sees. The caller writes the seed into the new feature's params
//! before appending it: one undo step, and the form's open arms the gizmo there.

use super::EngineState;

/// The new waypoint's base point and, on a route, the route's unit direction there.
#[derive(Debug, Clone, PartialEq)]
pub struct WaypointSeed {
    pub position: [f64; 3],
    pub direction: Option<[f64; 3]>,
    /// The spline the seed lies on, when it came from a selected route.
    pub route: Option<String>,
}

impl EngineState {
    /// Where a waypoint created now should start (see the module docs).
    pub fn waypoint_seed(&self) -> WaypointSeed {
        if let Some(seed) = self.waypoint_seed_on_route() {
            return seed;
        }
        let position = self.harness_middle().unwrap_or_else(|| self.view_centre_on_work_plane());
        WaypointSeed { position, direction: None, route: None }
    }

    /// The spline a selected entity's name belongs to: the spline itself, its
    /// edge `{id}:SplineEdge`, an anchor or edge of its sheet, or a face or
    /// edge of its harness bundle `WireHarness:{id}` (`…:Wire`, `…|…[n]`).
    pub fn waypoint_route_named(&self, name: &str) -> Option<String> {
        let base = name.strip_prefix(brep_kernel::BUNDLE_SOLID_PREFIX).unwrap_or(name);
        let id = base.split([':', '|', '[']).next().unwrap_or(base);
        self.is_spline_feature(id).then(|| id.to_string())
    }

    /// The one spline the selection names, if it names exactly one.
    fn selected_route(&self) -> Option<String> {
        let emphasis = &self.emphasis;
        let mut routes: Vec<String> = Vec::new();
        let names = emphasis.selected_edges.iter().chain(emphasis.selected_solids.iter()).chain(emphasis.selected_faces.iter()).map(String::as_str);
        for name in names.chain(emphasis.selected_vertices.iter().map(|v| v.solid.as_str())) {
            if let Some(id) = self.waypoint_route_named(name) {
                if !routes.contains(&id) {
                    routes.push(id);
                }
            }
        }
        (routes.len() == 1).then(|| routes.remove(0))
    }

    /// The spline's drawn curve as one polyline: every curve of its chain is
    /// its own edge, all named `{id}:SplineEdge`, drawn in chain order.
    fn route_polyline(&self, route: &str) -> Vec<[f64; 3]> {
        let name = format!("{route}:SplineEdge");
        let mut polyline: Vec<[f64; 3]> = Vec::new();
        for edge in self.scene.solid(route).into_iter().flat_map(|solid| solid.edges.iter()).filter(|edge| edge.name == name) {
            for p in &edge.polyline {
                let p = [p[0] as f64, p[1] as f64, p[2] as f64];
                if polyline.last().is_none_or(|last| distance(*last, p) > 1e-9) {
                    polyline.push(p);
                }
            }
        }
        polyline
    }

    fn waypoint_seed_on_route(&self) -> Option<WaypointSeed> {
        let route = self.selected_route()?;
        let polyline = self.route_polyline(&route);
        if polyline.len() < 2 {
            return None;
        }
        // Two neighbouring anchors picked: only the span between them.
        let anchors = self.spline_anchors(&route);
        let mut picked: Vec<usize> = self
            .emphasis
            .selected_vertices
            .iter()
            .filter(|v| v.solid == route)
            .filter_map(|v| {
                let (index, gap) = anchors
                    .iter()
                    .enumerate()
                    .map(|(i, a)| (i, distance(a.position, v.position)))
                    .min_by(|a, b| a.1.total_cmp(&b.1))?;
                (gap <= 1e-3 * (1.0 + norm(v.position))).then_some(index)
            })
            .collect();
        picked.sort_unstable();
        picked.dedup();
        let span = match picked.as_slice() {
            [a, b] if b - a == 1 => {
                let near = |p: [f64; 3]| -> usize {
                    (0..polyline.len()).min_by(|&i, &j| distance(polyline[i], p).total_cmp(&distance(polyline[j], p))).unwrap_or(0)
                };
                let (from, to) = (near(anchors[*a].position), near(anchors[*b].position));
                let (from, to) = (from.min(to), from.max(to));
                if to > from {
                    polyline[from..=to].to_vec()
                } else {
                    // The two anchors fall on one sample: their own middle.
                    let middle = lerp(anchors[*a].position, anchors[*b].position, 0.5);
                    let direction = unit(sub(anchors[*b].position, anchors[*a].position));
                    return Some(WaypointSeed { position: middle, direction, route: Some(route) });
                }
            }
            _ => polyline,
        };
        let (position, direction) = arc_length_middle(&span)?;
        Some(WaypointSeed { position, direction, route: Some(route) })
    }

    /// The middle of the bounding box of every spline's drawn curve and every
    /// harness bundle, or `None` when the document has no harness.
    fn harness_middle(&self) -> Option<[f64; 3]> {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        let mut grow = |p: [f64; 3]| {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k]);
                hi[k] = hi[k].max(p[k]);
            }
        };
        for index in 0..self.history_len() {
            let Some(id) = self.feature_id_at(index) else { continue };
            if self.is_spline_feature(&id) {
                for p in self.route_polyline(&id) {
                    grow(p);
                }
            }
        }
        for solid in self.scene.solids() {
            if solid.name.starts_with(brep_kernel::BUNDLE_SOLID_PREFIX) && solid.bbox.min[0] <= solid.bbox.max[0] {
                grow(solid.bbox.min);
                grow(solid.bbox.max);
            }
        }
        (lo[0] <= hi[0] && lo.iter().chain(hi.iter()).all(|v| v.is_finite())).then(|| lerp(lo, hi, 0.5))
    }

    /// Where the view's centre line meets the working plane; the view target
    /// dropped onto the plane when the line runs along it or away from it.
    fn view_centre_on_work_plane(&self) -> [f64; 3] {
        // XY: a feature cannot be created while a sketch is open (sketch mode
        // takes the shell over), so no other working plane is active here.
        let (normal, origin) = ([0.0, 0.0, 1.0], [0.0, 0.0, 0.0]);
        let eye = self.camera.eye;
        let target = self.camera.target;
        let along = sub(target, eye);
        let denominator = dot(normal, along);
        if denominator.abs() > 1e-9 {
            let t = dot(normal, sub(origin, eye)) / denominator;
            if t >= 0.0 && t.is_finite() {
                return add(eye, scale(along, t));
            }
        }
        sub(target, scale(normal, dot(normal, sub(target, origin))))
    }
}

/// The point half way along a polyline by length, and the direction of the
/// segment it lies on.
fn arc_length_middle(polyline: &[[f64; 3]]) -> Option<([f64; 3], Option<[f64; 3]>)> {
    let total: f64 = polyline.windows(2).map(|w| distance(w[0], w[1])).sum();
    if !(total > 0.0) {
        return polyline.first().map(|p| (*p, None));
    }
    let mut left = total / 2.0;
    for w in polyline.windows(2) {
        let length = distance(w[0], w[1]);
        if length > 0.0 && left <= length {
            return Some((lerp(w[0], w[1], left / length), unit(sub(w[1], w[0]))));
        }
        left -= length;
    }
    let n = polyline.len();
    Some((polyline[n - 1], unit(sub(polyline[n - 1], polyline[n - 2]))))
}

/// The `transform.rotationEuler` (degrees, the kernel's intrinsic XYZ, see
/// `datum::rotate_euler_xyz`) that turns a waypoint's `+X` onto `direction`:
/// with no X turn, +X goes to `(cos b cos c, sin c, -cos c sin b)`.
pub fn waypoint_rotation_for(direction: [f64; 3]) -> [f64; 3] {
    let [x, y, z] = direction;
    let c = y.clamp(-1.0, 1.0).asin();
    let b = if x.abs() < 1e-12 && z.abs() < 1e-12 { 0.0 } else { (-z).atan2(x) };
    [0.0, b.to_degrees(), c.to_degrees()]
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    norm(sub(a, b))
}

fn lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    add(a, scale(sub(b, a), t))
}

fn unit(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm(a);
    (n > 1e-12).then(|| scale(a, 1.0 / n))
}

