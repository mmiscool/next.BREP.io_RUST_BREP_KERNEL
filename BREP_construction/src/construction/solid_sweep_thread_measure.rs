//! How far a tooth space built by the slices stands off the sweep it is cut by, read on its faces
//! between the points it was laid through (those lie on the sweep's boundary whatever is wrong).
use super::{gear_frame, time_scale, window, MarginReader, RingBlank, ThreadTool, TwoTurns, Vec3, MAX_SAMPLES, TAU};

/// Stations across one span of a face's knots: none on a knot, where the traced points lie.
const ACROSS: [f64; 3] = [0.2, 0.5, 0.8];
const ALONG: [f64; 1] = [0.5];
/// A station reading no farther inside the sweep than this is not asked of the neighbours.
const HELD: f64 = 1e-6;

/// The kernel's own resolution on the gear of `blank`: 1e-7 of its diagonal.
pub(super) fn resolution(blank: &RingBlank) -> f64 {
    let height = blank.face.max(blank.face_outer) - blank.bottom;
    1e-7 * (8.0 * blank.outer * blank.outer + height * height).sqrt()
}

/// [`super::swept_margin`] with every peak of the samples refined, not the three best samples alone: a
/// point several turns of the thread pass almost as closely can have its best among the others.
pub(super) fn peak_margin(tool: &ThreadTool, motion: &TwoTurns, x: Vec3) -> f64 {
    let step = time_scale(tool, motion, x).0;
    let reader = MarginReader::new(tool, motion);
    let mut top = -1.0f64;
    for (a, b) in window(tool, motion, x) {
        let n = ((b - a) / step).ceil().clamp(2.0, MAX_SAMPLES as f64) as usize;
        let time = |i: usize| a + (b - a) * i as f64 / n as f64;
        let samples: Vec<f64> = (0..=n).map(|i| reader.value(x, time(i))).collect();
        for i in 0..=n {
            let (before, after) = (i.saturating_sub(1), (i + 1).min(n));
            if samples[i] < samples[before] || samples[i] < samples[after] {
                continue;
            }
            let (mut l, mut h) = (time(before), time(after));
            for _ in 0..60 {
                let (c, e) = (l + 0.382 * (h - l), h - 0.382 * (h - l));
                if reader.value(x, c) > reader.value(x, e) { h = e } else { l = c }
            }
            top = top.max(samples[i]).max(reader.value(x, 0.5 * (l + h)));
        }
    }
    top
}

/// The farthest `space` stands off the sweep's boundary, at stations on every knot span of its
/// faces within the blank, less those a neighbouring space, a pitch either way, cuts away. The
/// stations are read in turn on each of the `teeth` places the space is copied to, so a sweep
/// that does not repeat from tooth to tooth is seen as well.
pub(super) fn space_off(tool: &ThreadTool, motion: &TwoTurns, blank: &RingBlank, teeth: usize, space: &crate::BrepSolid) -> Result<f64, String> {
    let (o, d, _, _) = gear_frame(motion);
    let pitch = TAU / teeth as f64;
    let mut stations = Vec::new();
    for face in space.shells.iter().flat_map(|shell| &shell.faces) {
        let surface = &face.surface;
        let spans = |knots: &[f64], domain: [f64; 2]| -> Vec<(f64, f64)> {
            knots.windows(2).filter(|k| k[1] - k[0] > 1e-9 * (domain[1] - domain[0]) && k[0] >= domain[0] && k[1] <= domain[1]).map(|k| (k[0], k[1])).collect()
        };
        let (us, vs) = (spans(&surface.knots_u, surface.domain_u()?), spans(&surface.knots_v, surface.domain_v()?));
        for &(u0, u1) in &us {
            for &(v0, v1) in &vs {
                for a in ACROSS {
                    for b in ALONG {
                        let x = surface.evaluate(u0 + a * (u1 - u0), v0 + b * (v1 - v0))?;
                        let rel = x.sub(o);
                        let z = rel.dot(d);
                        let r = rel.sub(d.scale(z)).length();
                        if r > blank.inner && r < blank.outer && z > blank.bottom && z < blank.face_at(r) {
                            stations.push(x);
                        }
                    }
                }
            }
        }
    }
    if stations.is_empty() {
        return Err("no part of the space lies within the blank".into());
    }
    // The web build has no threads.
    let threads = if cfg!(target_arch = "wasm32") { 1 } else { 4.min(stations.len()) };
    let read = |k: usize, space: crate::BrepSolid| -> Result<f64, String> {
        let mut worst = 0.0f64;
        for (i, &x) in stations.iter().enumerate().skip(k).step_by(threads) {
            let placed = o.add(x.sub(o).rotate_about(d, (i % teeth) as f64 * pitch));
            let margin = peak_margin(tool, motion, placed);
            let mut cut = false;
            for turn in [pitch, -pitch] {
                if margin > HELD && !cut {
                    let turned = o.add(x.sub(o).rotate_about(d, turn));
                    cut = matches!(crate::classify_point(turned, &space, 1e-9)?.class, crate::PointClass::In);
                }
            }
            if !cut {
                worst = worst.max(margin.abs());
            }
        }
        Ok(worst)
    };
    if threads == 1 {
        return read(0, space.clone());
    }
    std::thread::scope(|scope| {
        let handles: Vec<_> = (0..threads).map(|k| (k, space.clone())).map(|(k, space)| scope.spawn(move || read(k, space))).collect();
        let mut worst = 0.0f64;
        for handle in handles {
            worst = worst.max(handle.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic))?);
        }
        Ok(worst)
    })
}
