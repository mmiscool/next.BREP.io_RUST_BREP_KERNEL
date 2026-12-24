//! Layer guides for a solved flush groove section.

use super::{Flat, start};
use serde::{Deserialize, Serialize};

/// A vertical band of the verified fill. The endpoints are
/// [height, left, right] in the (across, opening) plane.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct GrooveBand {
    pub bottom: [f64; 3],
    pub top: [f64; 3],
    #[serde(default, skip_serializing_if = "no_arcs")]
    arcs: [Option<FlankArc>; 2],
}

fn no_arcs(arcs: &[Option<FlankArc>; 2]) -> bool {
    arcs.iter().all(Option::is_none)
}

impl GrooveBand {
    pub fn linear(bottom: [f64; 3], top: [f64; 3]) -> Self {
        Self { bottom, top, arcs: [None; 2] }
    }

    /// Intersect both flanks with a level inside the band.
    pub fn interval_at(&self, height: f64) -> Option<[f64; 2]> {
        let [low, left0, right0] = self.bottom;
        let [high, left1, right1] = self.top;
        if !(low <= height && height <= high && low < high) {
            return None;
        }
        let fraction = (height - low) / (high - low);
        let at = |arc: Option<FlankArc>, from, to| match arc {
            Some(_) if height == low => Some(from),
            Some(_) if height == high => Some(to),
            Some(arc) => arc.at(height),
            None => Some(from + (to - from) * fraction),
        };
        Some([
            at(self.arcs[0], left0, left1)?,
            at(self.arcs[1], right0, right1)?,
        ])
    }
}

/// A J/U root arc stays in one lower quadrant. That gives one circle
/// intersection at each height, with x monotone over the whole flank.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
struct FlankArc {
    centre: [f64; 2],
    radius: f64,
    side: f64,
}

impl FlankArc {
    fn from_outline(from: [f64; 2], to: [f64; 2], centre: [f64; 2], through: [f64; 2]) -> Option<Self> {
        let side = (through[0] - centre[0]).signum();
        let distance = |point: [f64; 2]| (point[0] - centre[0]).hypot(point[1] - centre[1]);
        let radius = distance(from);
        if !(radius.is_finite() && radius > 0.0 && from[1] < through[1] && through[1] < to[1]
            && to[1] <= centre[1] && through[0] != centre[0]
            && [from, through, to].into_iter().all(|p| {
                side * (p[0] - centre[0]) >= 0.0 && (distance(p) / radius - 1.0).abs() <= 1e-10
            }))
        {
            return None;
        }
        Some(Self { centre, radius, side })
    }

    fn at(self, height: f64) -> Option<f64> {
        let depth = (self.centre[1] - height) / self.radius;
        if !(0.0..=1.0).contains(&depth) {
            return None;
        }
        let x = self.centre[0] + self.side * self.radius * ((1.0 - depth) * (1.0 + depth)).sqrt();
        x.is_finite().then_some(x)
    }
}

#[derive(Clone, Copy)]
struct Flank {
    low: [f64; 2],
    high: [f64; 2],
    arc: Option<FlankArc>,
}

impl Flank {
    fn at(self, height: f64) -> Option<f64> {
        let ([x0, y0], [x1, y1]) = (self.low, self.high);
        match self.arc {
            Some(_) if height == y0 => Some(x0),
            Some(_) if height == y1 => Some(x1),
            Some(arc) => arc.at(height),
            None => Some(x0 + (height - y0) * (x1 - x0) / (y1 - y0)),
        }
    }
}

pub(super) fn bands(outline: &[Flat]) -> Result<Vec<GrooveBand>, &'static str> {
    let mut flanks = Vec::new();
    let mut levels = Vec::new();
    for &edge in outline {
        let from = start(std::slice::from_ref(&edge));
        let to = edge.end();
        let (low, high) = if from[1] <= to[1] { (from, to) } else { (to, from) };
        levels.push(from[1]);
        let arc = match edge {
            Flat::Line(..) if low[1] == high[1] => continue,
            Flat::Line(..) => None,
            Flat::Arc { centre, through, .. } => Some(
                FlankArc::from_outline(low, high, centre, through)
                    .ok_or("The circular groove flank must open monotonically toward the approach face")?,
            ),
        };
        flanks.push(Flank { low, high, arc });
    }
    levels.sort_by(f64::total_cmp);
    levels.dedup();
    let mut bands = Vec::new();
    for heights in levels.windows(2) {
        let (y0, y1) = (heights[0], heights[1]);
        let mut sides = Vec::new();
        for &flank in &flanks {
            if flank.low[1] <= y0 && flank.high[1] >= y1 {
                let ends = [y0, y1].map(|y| flank.at(y));
                let [Some(x0), Some(x1)] = ends else { return Err("A layer misses the circular groove flank"); };
                sides.push(([x0, x1], flank.arc));
            }
        }
        if sides.len() != 2 {
            return Err("A groove layer must span one continuous fill");
        }
        sides.sort_by(|(a, _), (b, _)| (a[0] + a[1]).total_cmp(&(b[0] + b[1])));
        let [(left, left_arc), (right, right_arc)] = [sides[0], sides[1]];
        if left[0] > right[0] || left[1] >= right[1] || left[0] < left[1] || right[0] > right[1]
            || left_arc.is_some_and(|arc| arc.side > 0.0)
            || right_arc.is_some_and(|arc| arc.side < 0.0)
        {
            return Err("The groove must open continuously toward the approach face");
        }
        bands.push(GrooveBand {
            bottom: [y0, left[0], right[0]],
            top: [y1, left[1], right[1]],
            arcs: [left_arc, right_arc],
        });
    }
    if bands.is_empty() || bands.windows(2).any(|p| p[0].top.iter().zip(p[1].bottom).any(|(a, b)| (a - b).abs() > 1e-8)) {
        return Err("The groove has a step or no supported fill");
    }
    Ok(bands)
}
