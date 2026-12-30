use super::Expr;
use crate::board::{
    Board, BoardCutout, MAX_CUTOUT_CORNERS, MAX_CUTOUTS,
    profile::{ProfileEdge, ProfilePoint, ProfileRing},
};
use std::collections::BTreeMap;

/// Edge.Cuts has no outer/cutout tags, and the edges may arrive in any order.
#[derive(Default)]
pub(super) struct Profile {
    edges: Vec<ProfileEdge>,
    adjacent: BTreeMap<ProfilePoint, Vec<usize>>,
}

impl Profile {
    pub(super) fn add(&mut self, item: &Expr) -> Result<(), String> {
        let kind = item.head();
        if !matches!(
            kind,
            "gr_line" | "gr_arc" | "gr_circle" | "gr_rect" | "gr_poly"
        ) {
            return Err(format!(
                "unsupported Edge.Cuts shape '{kind}'; use lines and circular arcs"
            ));
        }
        for field in item.list().iter().skip(1) {
            match field.head() {
                "start" | "end" | "mid" | "center" | "pts" | "stroke" | "layer" | "uuid" | "locked" => {}
                "fill" if matches!(field.arg(1), "no" | "none") => {}
                other => return Err(format!("unsupported Edge.Cuts {kind} setting '{other}'")),
            }
        }
        let at = |name| nm_xy(item.required(name)?);
        let points = match kind {
            "gr_line" => {
                return self.edge(ProfileEdge::Line {
                    start: at("start")?,
                    end: at("end")?,
                });
            }
            "gr_arc" => {
                return self.edge(ProfileEdge::Arc {
                    start: at("start")?,
                    through: at("mid")?,
                    end: at("end")?,
                });
            }
            "gr_circle" => {
                let center = at("center")?;
                let start = at("end")?;
                let (dx, dy) = (start.x - center.x, start.y - center.y);
                let opposite = ProfilePoint {
                    x: center.x - dx,
                    y: center.y - dy,
                };
                self.edge(ProfileEdge::Arc {
                    start,
                    through: ProfilePoint {
                        x: center.x - dy,
                        y: center.y + dx,
                    },
                    end: opposite,
                })?;
                return self.edge(ProfileEdge::Arc {
                    start: opposite,
                    through: ProfilePoint {
                        x: center.x + dy,
                        y: center.y - dx,
                    },
                    end: start,
                });
            }
            "gr_rect" => {
                let a = at("start")?;
                let b = at("end")?;
                vec![
                    a,
                    ProfilePoint { x: b.x, y: a.y },
                    b,
                    ProfilePoint { x: a.x, y: b.y },
                ]
            }
            _ => {
                let mut points = item
                    .required("pts")?
                    .list()
                    .iter()
                    .skip(1)
                    .map(|p| {
                        if p.head() != "xy" {
                            return Err(format!(
                                "unsupported Edge.Cuts polygon point '{}'",
                                p.head()
                            ));
                        }
                        nm_xy(p)
                    })
                    .collect::<Result<Vec<_>, String>>()?;
                if points.len() > 1 && points.first() == points.last() {
                    points.pop();
                }
                points
            }
        };
        if points.len() < 3 {
            return Err(format!("Edge.Cuts {kind} needs at least three corners"));
        }
        for (&start, &end) in points.iter().zip(points.iter().cycle().skip(1)) {
            self.edge(ProfileEdge::Line { start, end })?;
        }
        Ok(())
    }

    fn edge(&mut self, edge: ProfileEdge) -> Result<(), String> {
        let [a, b] = edge.endpoints();
        if a == b {
            return Err(format!("zero-length Edge.Cuts edge at {a:?}"));
        }
        let neighbors = self.adjacent.entry(a).or_default();
        if neighbors
            .iter()
            .any(|&i| self.edges[i] == edge || self.edges[i].reversed() == edge)
        {
            return Err(format!("duplicate Edge.Cuts edge from {a:?} to {b:?}"));
        }
        neighbors.push(self.edges.len());
        self.adjacent.entry(b).or_default().push(self.edges.len());
        self.edges.push(edge);
        Ok(())
    }

    pub(super) fn place(mut self, board: &mut Board) -> Result<(), String> {
        for (point, neighbors) in &self.adjacent {
            if neighbors.len() != 2 {
                return Err(format!("open or branching Edge.Cuts at {point:?}"));
            }
        }
        let mut rings = Vec::new();
        while let Some((start, neighbors)) = self.adjacent.pop_first() {
            let mut current = start;
            let mut index = neighbors[0];
            let mut edges = Vec::new();
            loop {
                let mut edge = self.edges[index];
                if edge.endpoints()[0] != current {
                    edge = edge.reversed();
                }
                edges.push(edge);
                if edges.len() > MAX_CUTOUT_CORNERS {
                    return Err(format!(
                        "Edge.Cuts loop has more than {MAX_CUTOUT_CORNERS} edges"
                    ));
                }
                current = edge.endpoints()[1];
                if current == start {
                    break;
                }
                let neighbors = self
                    .adjacent
                    .remove(&current)
                    .expect("an Edge.Cuts loop has degree two");
                index = if neighbors[0] == index {
                    neighbors[1]
                } else {
                    neighbors[0]
                };
            }
            let ring = ProfileRing::from_edges(edges.clone())
                .map_err(|reason| format!("Edge.Cuts loop at {start:?} {reason}"))?;
            let area = ring.area();
            let ring = if area < 0. {
                ProfileRing::from_edges(
                    edges.into_iter().rev().map(ProfileEdge::reversed).collect(),
                )?
            } else {
                ring
            };
            rings.push((area.abs(), ring));
            if rings.len() > MAX_CUTOUTS + 1 {
                return Err(format!("Edge.Cuts exceeds {MAX_CUTOUTS} cutouts"));
            }
        }
        rings.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut rings = rings.into_iter().map(|(_, ring)| ring);
        board.outline = rings
            .next()
            .ok_or("Edge.Cuts needs a closed board profile")?;
        for ring in rings {
            if let Some(problem) = board.cutout_profile_problem(&ring, None) {
                return Err(format!("Edge.Cuts inner loop {problem}"));
            }
            board.cutouts.push(BoardCutout::new(ring));
        }
        Ok(())
    }
}

fn nm_xy(expr: &Expr) -> Result<ProfilePoint, String> {
    let coordinate = |index| {
        let scaled = expr.number(index)? * 1_000_000.;
        let rounded = scaled.round();
        if (rounded - scaled).abs() > 0.00005 {
            return Err("Edge.Cuts coordinates require more than nanometre precision".to_owned());
        }
        Ok(rounded as i64)
    };
    Ok(ProfilePoint {
        x: coordinate(1)?,
        y: coordinate(2)?,
    })
}
