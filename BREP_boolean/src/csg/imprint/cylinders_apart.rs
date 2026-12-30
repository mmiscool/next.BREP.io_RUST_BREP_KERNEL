//! Two exact cylinders whose walls part inside the faces are two surfaces, however close.
//!
//! The pair reading calls two carriers one surface when enough samples are close and every close
//! one is parallel; it does not count the samples that are far. A pin a hair off its bore is close
//! and parallel along the two rulings where the walls cross, and those samples alone pass. Read as
//! one surface, the walls were not cut along both rulings and selection dropped the ones beside the
//! gap as copies: the union came back with the gap filled.
//!
//! Where both carriers are exact cylinders the distance between the walls is closed form. They are
//! two surfaces when, somewhere both faces cover, it passes [`bar`]. Not the axes alone: a face
//! trimmed to a strip beside a crossing ruling can be one surface with the other although their
//! axes differ. Any other pair, and a shared region that cannot be read, keeps today's answer.
//!
//! Being two surfaces they must be cut, and the marcher finds no way along walls this nearly
//! tangent: every seed reads as a touch. [`rulings`] gives the crossings of parallel cylinders in
//! closed form where the ordinary exact lane declines them for their small angle. A pair proven to
//! cross that still gets no section is refused ([`uncut`]); it must not leave as a body.
//!
//! REQUIRES `BREP_ASSEMBLY_EDGE_OFF_CARRIERS_REFUSED`: some pairs cut here reach the assembler and
//! leave it with an edge off its face, and only that guard sees them.
//!
//! KNOWN LIMIT: under twice the weld floor the assembler would weld the two rims, so there the bar
//! is that floor, not ten resolutions. On a part under about 20 across, a gap between the two
//! stays filled.
//!
//! KNOWN LIMIT: a crossing is looked for on five lines along each face's trim. Where a slot leaves of
//! both crossings only a bridge between two of those lines, the walls are still two surfaces and
//! are cut in closed form where that places the lines, but nothing says that they cross, so a pair
//! left uncut there is not refused here.
//!
//! `driver::distinct_cylinder_carriers` asks a narrower question for the re-seated attempt alone:
//! whether the axes lie apart, by 100 tolerances and more on a larger radius. It reads neither a
//! tilt, nor the radii, nor the faces.
use super::{FaceRecord, NurbsCurve, NurbsSurface, Vec3};
use crate::{parameter_point_in_face, project_point_to_surface, KernelRefusal, KernelStage, PolygonClass, RefusalClass, Vec2};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_CYLINDERS_APART", false)
}

/// Stations round and along the box of a face's trim.
const ROUND: usize = 32;
const ALONG: usize = 5;

/// How far the walls may part and still be read as one: what the tolerance rule keeps apart, held
/// above the rims the assembler would weld.
fn bar(r: f64) -> f64 {
    (10.0 * r).max(2.0 * crate::tolerance::WELD_FLOOR)
}

struct Cylinder {
    origin: Vec3,
    axis: Vec3,
    radius: f64,
}

impl Cylinder {
    fn of(surface: &NurbsSurface) -> Option<Self> {
        match surface.analytic()? {
            crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } if rho0 == rho1 => {
                Some(Self { origin: frame.origin, axis: frame.axis, radius: *rho0 })
            }
            _ => None,
        }
    }

    /// How far `point` stands outside the wall, negative inside.
    fn off(&self, point: Vec3) -> f64 {
        point.sub(self.origin).cross(self.axis).length() - self.radius
    }
}

/// What one face reads against the other's wall.
struct Parted {
    /// The farthest the walls stand apart over the points both faces cover.
    gap: f64,
    /// Whether the walls cross where both faces cover them.
    crosses: bool,
}

/// `face` read against `wall`, the wall of `other`. `None` where they share no point read or the
/// trims cannot be read.
///
/// Walls standing clear outside at one station and inside at the next cross in between. That says
/// nothing of the faces: a slot may have taken the crossing away, one narrower than the stations
/// stand apart too, and a face may end beside it. So the crossing is found on the whole wall, and it
/// counts where both faces cover it as far as the bar to either side.
fn parts(face: &FaceRecord, other: &FaceRecord, wall: &Cylinder, r: f64) -> Option<Parted> {
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
        let [s0, s1] = coedge.pcurve.domain().ok()?;
        for k in 0..=16 {
            let uv = coedge.pcurve.evaluate(s0 + (s1 - s0) * f64::from(k) / 16.0).ok()?;
            for (axis, value) in [uv.x, uv.y].into_iter().enumerate() {
                (low[axis], high[axis]) = (low[axis].min(value), high[axis].max(value));
            }
        }
    }
    // Round the wall more densely than along it, whichever way the chart runs.
    let round_is_u = face.surface.degree_u > 1;
    let (ring, line) = if round_is_u { (0, 1) } else { (1, 0) };
    let place = |round: f64, along: f64| if round_is_u { Vec2 { x: round, y: along } } else { Vec2 { x: along, y: round } };
    let off = |uv: Vec2| Some(wall.off(face.surface.evaluate(uv.x, uv.y).ok()?));
    let covered = |uv: Vec2| -> Option<bool> {
        if parameter_point_in_face(face, uv, 1e-9).ok()? != PolygonClass::Inside {
            return Some(false);
        }
        let foot = project_point_to_surface(&other.surface, face.surface.evaluate(uv.x, uv.y).ok()?).ok()?;
        Some(parameter_point_in_face(other, Vec2 { x: foot.u, y: foot.v }, 1e-9).ok()? == PolygonClass::Inside)
    };
    let along = |j: usize| low[line] + (high[line] - low[line]) * (j as f64 + 0.5) / ALONG as f64;
    let mut gap = None::<f64>;
    for j in 0..ALONG {
        for i in 0..ROUND {
            let uv = place(low[ring] + (high[ring] - low[ring]) * (i as f64 + 0.5) / ROUND as f64, along(j));
            if covered(uv)? {
                gap = Some(gap.unwrap_or(0.0).max(off(uv)?.abs()));
            }
        }
    }
    let gap = gap?;
    let [start, end] = if round_is_u { face.surface.domain_u() } else { face.surface.domain_v() }.ok()?;
    let at = |round: f64, j: usize| place(start + (end - start) * (round / ROUND as f64).rem_euclid(1.0), along(j));
    // The bar in stations, from the wall's length round over its chart.
    let beside = bar(r) / (std::f64::consts::TAU * wall.radius) * ROUND as f64;
    let mut crosses = false;
    for j in 0..ALONG {
        let mut stations = Vec::with_capacity(ROUND + 1);
        for round in (0..ROUND).map(|i| i as f64 + 0.5) {
            stations.push((round, off(at(round, j))?));
        }
        stations.retain(|(_, off)| off.abs() > r);
        // The first station again after the last: only a wall that closes on itself is covered between.
        if let Some(&(round, off)) = stations.first() {
            stations.push((round + ROUND as f64, off));
        }
        for pair in stations.windows(2).filter(|pair| pair[0].1 * pair[1].1 < 0.0) {
            let [mut near, mut far] = [pair[0].0, pair[1].0];
            for _ in 0..40 {
                let half_way = 0.5 * (near + far);
                if off(at(half_way, j))? * pair[0].1 > 0.0 {
                    near = half_way;
                } else {
                    far = half_way;
                }
            }
            crosses |= covered(at(near - beside, j))? && covered(at(far + beside, j))?;
        }
    }
    Some(Parted { gap, crosses })
}

/// No point of `face`, on `own`, stands farther off `wall` than this: how far the axes part over the
/// length the carrier runs, and the radii.
fn most_apart(face: &FaceRecord, own: &Cylinder, wall: &Cylinder) -> Option<f64> {
    let across = |along: f64| own.origin.add(own.axis.scale(along)).sub(wall.origin).cross(wall.axis).length();
    let [low, high] = reach(&face.surface, own.origin, own.axis)?;
    // Across the other axis a leaning circle reads as an ellipse, out by its radius times this.
    let tilt = own.axis.cross(wall.axis).length();
    Some(across(low).max(across(high)) + (own.radius - wall.radius).abs() + own.radius * tilt * tilt)
}

/// `Some` where both faces are exact cylinders whose walls part by more than the bar somewhere both
/// cover, read from either face; and in it whether the walls are proven to cross there. No
/// resolution, no answer.
pub(super) fn apart(first: &FaceRecord, second: &FaceRecord) -> Option<bool> {
    if !enabled() {
        return None;
    }
    let r = super::loopback::working_resolution()?;
    let (one, two) = (Cylinder::of(&first.surface)?, Cylinder::of(&second.surface)?);
    let bar = bar(r);
    // Walls on one axis with one radius, whose copies are the common case, need no reading.
    if most_apart(first, &one, &two)? <= bar && most_apart(second, &two, &one)? <= bar {
        return None;
    }
    let read = [parts(first, second, &two, r), parts(second, first, &one, r)];
    let gap = read.iter().flatten().fold(0.0f64, |so_far, parted| so_far.max(parted.gap));
    let crosses = read.iter().flatten().any(|parted| parted.crosses);
    let yes = gap > bar;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("cylinders {}x{}: walls part by {gap:.3e}, bar {bar:.3e}, apart {yes}, cross {crosses}", first.id, second.id);
    }
    yes.then_some(crosses)
}

/// The refusal of a pair proven to cross that no lane could cut.
pub(super) fn uncut(first: &FaceRecord, second: &FaceRecord) -> KernelRefusal {
    KernelRefusal::new(
        RefusalClass::TangentNodeSingularity,
        KernelStage::Intersect,
        format!(
            "boolean: the nearly equal cylinders of faces {} and {} cross, and no section along the crossing was found",
            first.id, second.id
        ),
    )
}

/// The part of the line through `origin` along `axis` that `surface` runs beside.
fn reach(surface: &NurbsSurface, origin: Vec3, axis: Vec3) -> Option<[f64; 2]> {
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for control in surface.control_points.iter().flatten() {
        let along = control.point().ok()?.sub(origin).dot(axis);
        (low, high) = (low.min(along), high.max(along));
    }
    (low < high).then_some([low, high])
}

/// The rulings where two cylinders found [`apart`] cross, over the length their carriers share: both,
/// or none where the closed form proves one stands clear inside the other. `None` leaves the pair to
/// the marcher.
///
/// Near walls cross at a small angle, and whatever moves one of them sideways moves the crossing by
/// that over the angle's sine: at 1e-5 rad an axis out of parallel by a hundredth of a resolution
/// moves it a thousand resolutions, while both ends still read on both walls. So the crossing is
/// taken only where that error, from the axes' drift over the length and from rounding, is small
/// against the resolution.
pub(super) fn rulings(first: &NurbsSurface, second: &NurbsSurface, tolerance: f64) -> Option<Vec<NurbsCurve>> {
    let r = super::loopback::working_resolution()?;
    let (one, two) = (Cylinder::of(first)?, Cylinder::of(second)?);
    let (a, b) = (reach(first, one.origin, one.axis)?, reach(second, one.origin, one.axis)?);
    let (low, high) = (a[0].max(b[0]), a[1].min(b[1]));
    let across = two.origin.sub(one.origin);
    let lift = across.dot(one.axis);
    let across = across.sub(one.axis.scale(lift));
    let (offset, step, sum) = (across.length(), one.radius - two.radius, one.radius + two.radius);
    let far = low.abs().max(high.abs()) + lift.abs();
    let size = far + sum + one.origin.length().max(two.origin.length());
    let sideways = one.axis.cross(two.axis).length() * far + 16.0 * f64::EPSILON * size;
    if !(high - low > tolerance && offset < sum) {
        return None;
    }
    if step.abs() - offset > r + sideways {
        return Some(Vec::new());
    }
    let toward = across.scale(1.0 / offset);
    let along = 0.5 * (offset + step * sum / offset);
    let aside = (one.radius * one.radius - along * along).sqrt();
    let error = sideways * one.radius * two.radius / (offset * aside);
    // A NaN, where the walls do not cross, declines.
    let placed = 2.0 * aside >= 10.0 * r && error <= 0.1 * r;
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("cylinder rulings {:.3e} apart, placed within {error:.3e} of {r:.3e}: {placed}", 2.0 * aside);
    }
    if !placed {
        return None;
    }
    let line = |side: f64| {
        let foot = one.origin.add(toward.scale(along)).add(one.axis.cross(toward).scale(side));
        crate::make_line(foot.add(one.axis.scale(low)), foot.add(one.axis.scale(high))).ok()
    };
    Some(vec![line(aside)?, line(-aside)?])
}
