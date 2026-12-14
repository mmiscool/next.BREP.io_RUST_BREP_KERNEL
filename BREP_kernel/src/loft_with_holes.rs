//! A loft through sections that have holes.
//!
//! Each section is a list of closed loops in any order: the outline is the one that bounds the
//! most area, and every other loop is a hole inside it. The outlines are lofted into one solid,
//! the holes into one solid per run of holes across the sections, and the runs are cut from the
//! outline's loft.
//!
//! Holes are paired between neighbouring sections by where they sit, never by their place in
//! the list: a hole goes with the hole of the next section that lies nearest it, measured from
//! each section's outline, and only where each of the two is the other's nearest. A hole with
//! no such partner, sections with different numbers of holes and a hole outside its outline are
//! refused by name.
use crate::{boolean_operation_nary, loft_profile_brep, BooleanOperation, BrepSolid, KernelRefusal, KernelStage, NurbsCurve, Vec3};

/// One loop read off its curves: points round it, the vector area (twice the area times its
/// unit normal, by Newell) and the mean of its points.
struct ReadLoop {
    curves: Vec<NurbsCurve>,
    points: Vec<Vec3>,
    area: Vec3,
    centre: Vec3,
}

fn refuse(what: &str, message: String) -> KernelRefusal {
    KernelRefusal::input(KernelStage::Collect, what, format!("loftWithHoles: {message}"))
}

fn read_loop(curves: &[NurbsCurve], section: usize, index: usize) -> Result<ReadLoop, KernelRefusal> {
    let bad = |message: String| refuse("loft_loop", format!("section {section}, loop {index}: {message}"));
    if curves.is_empty() {
        return Err(bad("the loop has no curves".into()));
    }
    let mut points = Vec::new();
    for curve in curves {
        let [t0, t1] = curve.domain().map_err(bad)?;
        for k in 0..32 {
            points.push(curve.evaluate(t0 + (t1 - t0) * k as f64 / 32.0).map_err(bad)?);
        }
    }
    let n = points.len() as f64;
    let centre = points.iter().fold(Vec3::new(0.0, 0.0, 0.0), |sum, p| sum.add(*p)).scale(1.0 / n);
    let area = (0..points.len()).fold(Vec3::new(0.0, 0.0, 0.0), |sum, k| {
        sum.add(points[k].sub(centre).cross(points[(k + 1) % points.len()].sub(centre)))
    });
    Ok(ReadLoop { curves: curves.to_vec(), points, area, centre })
}

/// Whether `point` lies inside the loop `outline`, both seen along the outline's normal.
fn inside(outline: &ReadLoop, point: Vec3) -> bool {
    let Ok(normal) = outline.area.normalized() else { return false };
    let seed = if normal.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
    let Ok(u) = seed.sub(normal.scale(seed.dot(normal))).normalized() else { return false };
    let v = normal.cross(u);
    let flat = |p: Vec3| {
        let d = p.sub(outline.centre);
        (d.dot(u), d.dot(v))
    };
    let (x, y) = flat(point);
    let ring: Vec<(f64, f64)> = outline.points.iter().map(|p| flat(*p)).collect();
    let mut odd = false;
    for k in 0..ring.len() {
        let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
        if (a.1 > y) != (b.1 > y) && x < a.0 + (y - a.1) / (b.1 - a.1) * (b.0 - a.0) {
            odd = !odd;
        }
    }
    odd
}

/// The loop's curves run the way `normal` turns: reversed where its area points against it.
fn turned_with(lp: &ReadLoop, normal: Vec3) -> Result<Vec<NurbsCurve>, KernelRefusal> {
    if lp.area.dot(normal) >= 0.0 {
        return Ok(lp.curves.clone());
    }
    lp.curves.iter().rev().map(|c| c.reversed().map_err(|e| refuse("loft_loop", e))).collect()
}

/// The loops of one run through the sections, each turned the way `normal` turns and started
/// at the curve whose start lies nearest the previous section's start, measured from each
/// section's outline: so a square listed from another corner is not lofted twisted.
fn run_through(loops: &[(&ReadLoop, Vec3)], normal: Vec3) -> Result<Vec<Vec<NurbsCurve>>, KernelRefusal> {
    let mut out: Vec<Vec<NurbsCurve>> = Vec::with_capacity(loops.len());
    let mut previous: Option<Vec3> = None;
    for (lp, origin) in loops {
        let mut curves = turned_with(lp, normal)?;
        let starts: Vec<Vec3> = curves.iter().map(|c| c.evaluate(c.domain().map(|d| d[0]).unwrap_or(0.0)).map(|p| p.sub(*origin))).collect::<Result<_, _>>().map_err(|e| refuse("loft_loop", e))?;
        if let Some(before) = previous {
            let first = (0..starts.len()).min_by(|a, b| starts[*a].sub(before).length().total_cmp(&starts[*b].sub(before).length())).unwrap_or(0);
            curves.rotate_left(first);
            previous = Some(starts[first]);
        } else {
            previous = starts.first().copied();
        }
        out.push(curves);
    }
    Ok(out)
}

/// The loft through `sections`, each a list of closed loops (each a chain of curves) in any
/// order: the outlines lofted, less the loft of each run of holes. See the module docs.
pub fn loft_profile_with_holes(sections: &[Vec<Vec<NurbsCurve>>]) -> Result<BrepSolid, KernelRefusal> {
    if sections.len() < 2 {
        return Err(refuse("loft_sections", format!("a loft needs at least two sections, got {}", sections.len())));
    }
    // Each section: its outline (the loop bounding the most area) and its holes.
    let mut outlines: Vec<ReadLoop> = Vec::with_capacity(sections.len());
    let mut holes: Vec<Vec<ReadLoop>> = Vec::with_capacity(sections.len());
    for (s, section) in sections.iter().enumerate() {
        let mut loops = section.iter().enumerate().map(|(k, c)| read_loop(c, s, k)).collect::<Result<Vec<_>, _>>()?;
        if loops.is_empty() {
            return Err(refuse("loft_sections", format!("section {s} has no loop")));
        }
        let outer = (0..loops.len()).max_by(|a, b| loops[*a].area.length().total_cmp(&loops[*b].area.length())).unwrap();
        let outline = loops.remove(outer);
        for (k, hole) in loops.iter().enumerate() {
            if !(hole.area.length() < outline.area.length()) || !inside(&outline, hole.centre) {
                return Err(refuse("loft_hole_outside", format!("section {s}: a hole (loop {k} after its outline) does not lie inside the outline")));
            }
        }
        outlines.push(outline);
        holes.push(loops);
    }
    let count = holes[0].len();
    if let Some((s, h)) = holes.iter().enumerate().find(|(_, h)| h.len() != count) {
        return Err(refuse("loft_hole_count", format!("section 0 has {count} hole(s) and section {s} has {}: each hole needs a hole in every section to run through", h.len())));
    }
    let normal = outlines[0].area.normalized().map_err(|_| refuse("loft_loop", "section 0's outline bounds no area".into()))?;
    let outline_sections = run_through(&outlines.iter().map(|o| (o, o.centre)).collect::<Vec<_>>(), normal)?;
    let body = loft_profile_brep(&outline_sections)?;
    if count == 0 {
        return Ok(body);
    }
    // Runs of holes: each hole of section 0 followed through the sections by mutual nearness,
    // its place measured from its section's outline.
    let mut runs: Vec<Vec<usize>> = (0..count).map(|k| vec![k]).collect();
    for s in 0..sections.len() - 1 {
        let place = |t: usize, k: usize| holes[t][k].centre.sub(outlines[t].centre);
        let nearest = |from: usize, k: usize, to: usize| {
            (0..count).min_by(|a, b| place(from, k).sub(place(to, *a)).length().total_cmp(&place(from, k).sub(place(to, *b)).length())).unwrap()
        };
        for run in runs.iter_mut() {
            let k = *run.last().unwrap();
            let next = nearest(s, k, s + 1);
            if nearest(s + 1, next, s) != k {
                return Err(refuse(
                    "loft_hole_unpaired",
                    format!("section {s}'s hole about {:?} has no hole in section {} that it is nearest and that is nearest it back, so it cannot be paired", holes[s][k].centre, s + 1),
                ));
            }
            run.push(next);
        }
    }
    let mut operands = vec![body];
    for run in &runs {
        let hole_sections = run_through(&run.iter().enumerate().map(|(s, k)| (&holes[s][*k], outlines[s].centre)).collect::<Vec<_>>(), normal)?;
        operands.push(loft_profile_brep(&hole_sections)?);
    }
    boolean_operation_nary(&operands, BooleanOperation::Subtract)
}

