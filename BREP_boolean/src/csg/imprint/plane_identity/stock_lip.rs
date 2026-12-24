//! A subtract leaves only the part of the stock beyond the tool. For
//! co-oriented caps, negative stock heights lie inside the tool over their
//! common footprint. Only positive heights can leave a lip. Bound those on
//! the entire trimmed stock face, a superset of the footprint. Rule C lets
//! the existing boundary exchange absorb a lip thinner than r everywhere.
//! Union and common need their own choice of surviving side before the
//! same rule can be applied there. They retain ordinary sectioning.
use super::{FaceRecord, Plane};
use std::cell::Cell;

thread_local! { static STOCK_FIRST: Cell<bool> = const { Cell::new(false) }; }

pub(crate) fn active() -> bool {
    STOCK_FIRST.get()
}

/// The pair imprint and its memo lookup run synchronously in this scope.
pub(crate) fn with_stock_first<T>(build: impl FnOnce() -> T) -> T {
    struct Restore(bool);
    impl Drop for Restore {
        fn drop(&mut self) {
            STOCK_FIRST.set(self.0);
        }
    }
    let _restore = Restore(STOCK_FIRST.replace(true));
    build()
}

// is_affine allows a small parallelogram defect. Account for that
// bilinear term on the unit square and decline unequal weights or a
// poorly conditioned normal.
fn error(face: &FaceRecord, plane: &Plane) -> Option<f64> {
    let net = &face.surface.control_points;
    let weight = net[0][0].w;
    if !(weight > 0.0 && net.iter().flatten().all(|p| p.w == weight)) {
        return None;
    }
    let (u, v) = (plane.u.length(), plane.v.length());
    let sine = plane.u.cross(plane.v).length() / (u * v);
    if !sine.is_finite() || sine <= f64::EPSILON.sqrt() {
        return None;
    }
    let defect = net[1][1]
        .point()
        .ok()?
        .sub(plane.origin)
        .sub(plane.u)
        .sub(plane.v)
        .length();
    Some(defect + 128.0 * f64::EPSILON * (plane.origin.length() + u + v) / sine)
}

pub(super) fn height(stock: &FaceRecord, tool: &FaceRecord, r: f64) -> Option<f64> {
    let a = Plane::of(&stock.surface)?;
    let b = Plane::of(&tool.surface)?;
    let normal = if tool.same_sense {
        b.normal
    } else {
        b.normal.scale(-1.)
    };
    let alignment = a.normal.dot(normal);
    let outward_dot = if stock.same_sense {
        alignment
    } else {
        -alignment
    };
    if !outward_dot.is_finite() || outward_dot <= 0. {
        return None;
    }
    let pad = error(stock, &a)? + error(tool, &b)?;
    let [u0, u1] = stock.surface.domain_u().ok()?;
    let [v0, v1] = stock.surface.domain_v().ok()?;
    let signed = |x: f64, y: f64| {
        let u = (x - u0) / (u1 - u0);
        let v = (y - v0) / (v1 - v0);
        if !(0.0..=1.0).contains(&u) || !(0.0..=1.0).contains(&v) {
            return None;
        }
        let d = a
            .origin
            .sub(b.origin)
            .add(a.u.scale(u))
            .add(a.v.scale(v))
            .dot(normal);
        d.is_finite().then_some(d)
    };
    // An affine height reaches an extremum on the boundary. Positive
    // weights put each edge in its control hull. The hull bounds the
    // maximum, but only actual points on one connected loop prove a
    // crossing. In particular, a straddling control polygon is insufficient.
    let mut high = f64::NEG_INFINITY;
    let mut crosses = false;
    for lp in &stock.loops {
        let (mut below, mut above) = (false, false);
        for edge in &lp.coedges {
            let curve = &edge.pcurve;
            for pole in &curve.control_points {
                if !pole.w.is_finite() || pole.w <= 0. {
                    return None;
                }
                let p = pole.point().ok()?;
                high = high.max(signed(p.x, p.y)?);
            }
            if high + pad >= r {
                return None;
            }
            let p = curve.evaluate(curve.domain().ok()?[0]).ok()?;
            let d = signed(p.x, p.y)?;
            below |= d < -pad;
            above |= d > pad;
        }
        crosses |= below && above;
    }
    (crosses && high + pad < r).then_some(high + pad)
}
