//! Drafted extrusions meet at the sketch plane. A tiny residual from an
//! expression must not make the builder union a second, vanishing frustum.

pub(super) fn spans(front: f64, back: f64, degrees: f64) -> (f64, f64) {
    if !crate::switch!("BREP_EXTRUDE_ZERO_LEG", true)
        || !front.is_finite()
        || !back.is_finite()
        || front == 0.0
        || back == 0.0
    {
        return (front, back);
    }
    // Rule C. The longer normal span alone is a lower bound on the
    // source diagonal. Include taper displacement in the short leg's size.
    let long = front.abs().max(back.abs());
    let short = front.abs().min(back.abs());
    let r = brep_geometry::tolerance::DEFAULT_MODEL * long;
    if short < r && short.hypot(short * degrees.to_radians().tan()) < r {
        if front.abs() < back.abs() {
            return (0.0, back);
        }
        return (front, 0.0);
    }
    (front, back)
}

